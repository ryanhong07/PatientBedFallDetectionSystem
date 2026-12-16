#!/usr/bin/env python3
"""
Pre-Trial Sensor & Robot Connection Checker
===========================================
Verifies all 4 sensors + UR10e network/ROS 2 driver before running a trial:
  1. Ceiling Radar       (Infineon BGT60TR13C via ifxradarsdk)
  2. GSV-86 Force/Torque (ME-Messsysteme via USB serial + gsv86lib)
  3. Pressure Mat        (BedGuard via oob_plotter.py UDP or direct USB serial)
  4. UR10e Ethernet      (ping + Dashboard TCP port 29999)
  5. UR10e ROS 2 Driver  (TF base_link->tool0 + Dashboard services & mode)

Read-only: never moves the robot and never creates recording files.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import select
import socket
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
PRESSURE_SRC_DIR = PROJECT_ROOT / "pressure_sensor" / "PlottingScriptTUM" / "src"
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))


@dataclass
class CheckResult:
    name: str
    status: str  # "PASS", "WARN", "FAIL", "SKIP"
    detail: str
    hint: str = ""


def _detect_gsv_port(fallback: str = "/dev/ttyACM0") -> tuple[str, bool]:
    """Auto-detect ME-Messsysteme GSV-8 serial port via /dev/serial/by-id/."""
    by_id = Path("/dev/serial/by-id")
    if by_id.is_dir():
        for p in sorted(by_id.iterdir()):
            name = p.name.lower()
            if "gsv" in name or "me-messsysteme" in name:
                return str(p), True
    return fallback, False


def check_radar() -> CheckResult:
    try:
        import numpy as np
        from ifxradarsdk import get_version_full
        from ifxradarsdk.fmcw import DeviceFmcw
        from ifxradarsdk.fmcw.types import FmcwMetrics, FmcwSimpleSequenceConfig
    except ImportError as exc:
        return CheckResult(
            "Ceiling Radar (BGT60TR13C)",
            "FAIL",
            f"ifxradarsdk/numpy not installed: {exc}",
            "Activate .venv (`source .venv/bin/activate`) and install setup_instruction/requirements.txt.",
        )

    try:
        with DeviceFmcw() as device:
            sdk_ver = get_version_full()
            sensor_type = str(device.get_sensor_type())
            info = device.get_sensor_information()
            num_rx = int(info.get("num_rx_antennas", 3))

            metrics = FmcwMetrics(
                range_resolution_m=0.06,
                max_range_m=3.84,
                max_speed_m_s=4.0,
                speed_resolution_m_s=0.125,
                center_frequency_Hz=60_500_000_000,
            )
            sequence = device.create_simple_sequence(FmcwSimpleSequenceConfig())
            sequence.loop.repetition_time_s = 1.0 / 20.0
            chirp_loop = sequence.loop.sub_sequence.contents
            device.sequence_from_metrics(metrics, chirp_loop)

            chirp = chirp_loop.loop.sub_sequence.contents.chirp
            chirp.sample_rate_Hz = 2_000_000
            chirp.rx_mask = (1 << num_rx) - 1
            chirp.tx_mask = 1
            chirp.tx_power_level = 31
            chirp.if_gain_dB = 33
            chirp.lp_cutoff_Hz = 500000
            chirp.hp_cutoff_Hz = 80000
            device.set_acquisition_sequence(sequence)

            frames = []
            for _ in range(2):
                frame_contents = device.get_next_frame()
                arr = np.asarray(frame_contents[0], dtype=np.float32)
                frames.append(arr)

        last = frames[-1]
        if last.size == 0 or not np.all(np.isfinite(last)):
            return CheckResult(
                "Ceiling Radar (BGT60TR13C)",
                "FAIL",
                f"{sensor_type} returned empty or non-finite frame (shape={last.shape})",
                "Unplug and reconnect the radar USB cable and re-run check_connections.py.",
            )
        std_val = float(np.std(last))
        if std_val <= 0.0:
            return CheckResult(
                "Ceiling Radar (BGT60TR13C)",
                "FAIL",
                f"{sensor_type} returned constant/zero frame (shape={last.shape}, std=0.0)",
                "Check radar USB connection and power.",
            )
        return CheckResult(
            "Ceiling Radar (BGT60TR13C)",
            "PASS",
            f"{sensor_type} ({num_rx} RX, {len(frames)} frames OK, shape={tuple(last.shape)}, std={std_val:.4f}, sdk={sdk_ver})",
        )
    except Exception as exc:
        return CheckResult(
            "Ceiling Radar (BGT60TR13C)",
            "FAIL",
            f"Could not capture radar frame: {exc}",
            "Check USB cable, ensure no other radar script is running, and check `lsusb | grep 058b`.",
        )


def check_gsv_force(port: str | None, baudrate: int) -> tuple[CheckResult, set[str]]:
    detected_port, auto_found = (port, False) if port else _detect_gsv_port()
    excluded = {detected_port}
    try:
        excluded.add(os.path.realpath(detected_port))
    except Exception:
        pass

    if not os.path.exists(detected_port):
        return (
            CheckResult(
                "GSV-86 6-Axis Force",
                "FAIL",
                f"Serial port not found: {detected_port}",
                "Check USB cable and run `ls -la /dev/serial/by-id/`.",
            ),
            excluded,
        )

    if not os.access(detected_port, os.R_OK | os.W_OK):
        return (
            CheckResult(
                "GSV-86 6-Axis Force",
                "FAIL",
                f"Permission denied on {detected_port}",
                "Run `sudo usermod -aG dialout $USER && newgrp dialout` (or re-login).",
            ),
            excluded,
        )

    try:
        from gsv86lib import gsv86
    except ImportError as exc:
        return (
            CheckResult(
                "GSV-86 6-Axis Force",
                "FAIL",
                f"gsv86lib not installed: {exc}",
                "Activate .venv (`source .venv/bin/activate`).",
            ),
            excluded,
        )

    dev = None
    try:
        dev = gsv86(detected_port, baudrate)
        dev.StartTransmission()
        time.sleep(0.05)

        samples = []
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and len(samples) < 5:
            measurement = dev.ReadValue()
            if measurement is not None and getattr(measurement, "data", None) is not None:
                getters = [getattr(measurement, f"getChannel{i}", None) for i in range(1, 7)]
                if all(callable(g) for g in getters):
                    try:
                        vals_f = [float(g()) for g in getters]
                        if all(math.isfinite(v) for v in vals_f):
                            samples.append(vals_f)
                    except TypeError:
                        pass
            time.sleep(0.02)

        tag = "auto-detected" if auto_found else "configured"
        real_dev = os.path.realpath(detected_port)
        if samples:
            sample = samples[-1]
            if all(v == 0.0 for v in sample):
                return (
                    CheckResult(
                        "GSV-86 6-Axis Force",
                        "WARN",
                        f"{real_dev} ({tag}) returned {len(samples)} sample(s), but all 6 channels are 0.000",
                        "Verify load cell cable is connected to the GSV-86 amplifier.",
                    ),
                    excluded,
                )
            vals = ", ".join(f"{v:.3f}" for v in sample)
            return (
                CheckResult(
                    "GSV-86 6-Axis Force",
                    "PASS",
                    f"{real_dev} ({tag} @ {baudrate}, {len(samples)} samples OK) | ch1..6 = [{vals}]",
                ),
                excluded,
            )
        return (
            CheckResult(
                "GSV-86 6-Axis Force",
                "FAIL",
                f"Opened {real_dev} ({tag}), but no valid 6-axis sample arrived within 1.5s",
                "Verify GSV-86 amplifier is powered on and baudrate matches (default 230400).",
            ),
            excluded,
        )
    except Exception as exc:
        return (
            CheckResult(
                "GSV-86 6-Axis Force",
                "FAIL",
                f"Failed to read {detected_port}: {exc}",
                "Ensure no other process is using the port and check `dialout` permissions.",
            ),
            excluded,
        )
    finally:
        if dev is not None:
            try:
                if hasattr(dev, "StopTransmission"):
                    dev.StopTransmission()
            except Exception:
                pass


def check_pressure_mat(exclude_ports: set[str]) -> CheckResult:
    # 1) Check if oob_plotter.py GUI is already running via UDP PING
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", 0))
        sock.setblocking(False)
        sock.sendto(json.dumps({"cmd": "PING"}).encode("utf-8"), ("127.0.0.1", 50555))
        rlist, _, _ = select.select([sock], [], [], 0.25)
        if rlist:
            data, _ = sock.recvfrom(4096)
            msg = json.loads(data.decode("utf-8"))
            sock.close()
            if msg.get("ok"):
                return CheckResult(
                    "Pressure Mat (BedGuard)",
                    "PASS",
                    f"Connected via live oob_plotter.py GUI (recording={bool(msg.get('recording'))})",
                )
        sock.close()
    except Exception:
        pass

    # 2) Fall back to direct USB serial port discovery (mirrors record_all_sensors.py)
    try:
        import serial
        from serial.tools import list_ports
    except ImportError as exc:
        return CheckResult(
            "Pressure Mat (BedGuard)",
            "FAIL",
            f"pyserial not installed: {exc}",
            "Activate .venv (`source .venv/bin/activate`).",
        )

    excluded_real = {os.path.realpath(p) for p in exclude_ports if p}
    candidates = [
        p
        for p in list_ports.comports()
        if getattr(p, "vid", None) not in (None, 0x058B)
        and "ifx" not in (p.description or "").lower()
        and "infineon" not in (getattr(p, "manufacturer", "") or "").lower()
        and os.path.realpath(p.device) not in excluded_real
    ]

    if not candidates:
        return CheckResult(
            "Pressure Mat (BedGuard)",
            "FAIL",
            "No BedGuard USB serial port detected (and oob_plotter.py is not running)",
            "Plug in the Pressure Mat USB cable, or pass `--no-pressure` if running without the mat.",
        )

    dev_info = candidates[0]
    if not os.access(dev_info.device, os.R_OK | os.W_OK):
        return CheckResult(
            "Pressure Mat (BedGuard)",
            "FAIL",
            f"Found {dev_info.device} ({dev_info.description}), but permission denied",
            "Run `sudo usermod -aG dialout $USER && newgrp dialout`.",
        )

    if str(PRESSURE_SRC_DIR) not in sys.path:
        sys.path.insert(0, str(PRESSURE_SRC_DIR))
    try:
        from oob_serial_base import FrameParser
    except ImportError as exc:
        return CheckResult(
            "Pressure Mat (BedGuard)",
            "FAIL",
            f"Could not import oob_serial_base: {exc}",
            "Verify pressure_sensor/PlottingScriptTUM/src/oob_serial_base.py exists.",
        )

    # Probe live streaming: send "\ndebug simple\n" and verify at least 2 complete
    # frame cycles ({s, c, b, r}) + IMU frames arrive with finite values.
    required_cycle = {"s", "c", "b", "r"}
    complete_cycles = 0
    imu_frames = 0
    last_state = None
    last_cal = None
    cycle_seen: set[str] = set()
    mode_cmd = b"\ndebug simple\n"

    try:
        with serial.Serial(dev_info.device, baudrate=115200, timeout=0.1) as ser:
            try:
                ser.write(mode_cmd)
                ser.flush()
                parser = FrameParser()
                start_t = time.monotonic()
                last_cmd_t = start_t
                deadline = start_t + 3.5

                while time.monotonic() < deadline and (complete_cycles < 2 or imu_frames < 1):
                    chunk = ser.read(max(1, min(ser.in_waiting, 4096)))
                    events = parser.feed(chunk) if chunk else []
                    now = time.monotonic()

                    if parser.frames_ok == 0 and (now - last_cmd_t) > 1.2:
                        ser.write(mode_cmd)
                        ser.flush()
                        last_cmd_t = now

                    for kind, value, payload in events:
                        if kind == "text":
                            if parser.frames_ok == 0 and ("Unknown command:" in value or "serial debug messenger ready" in value):
                                ser.write(mode_cmd)
                                ser.flush()
                                last_cmd_t = time.monotonic()
                            continue

                        cycle_seen.add(value)
                        if value == "s" and len(payload) == 1:
                            last_state = struct.unpack("<B", payload)[0]
                        elif value == "c" and len(payload) == 80:
                            vals = struct.unpack("<20f", payload)
                            if all(math.isfinite(v) for v in vals):
                                last_cal = vals
                        elif value == "i" and len(payload) >= 21:
                            imu_frames += 1
                        elif value == "r":
                            if required_cycle.issubset(cycle_seen):
                                complete_cycles += 1
                            cycle_seen.clear()
            finally:
                try:
                    ser.write(b"debug off\n")
                    ser.flush()
                except Exception:
                    pass

        extra = f" (+{len(candidates) - 1} other candidate(s))" if len(candidates) > 1 else ""
        if complete_cycles < 2 or last_cal is None:
            return CheckResult(
                "Pressure Mat (BedGuard)",
                "FAIL",
                f"Opened {dev_info.device}, but only {complete_cycles} complete frame cycle(s) & {imu_frames} IMU frame(s) arrived in 3.5s",
                "Power-cycle or reconnect the BedGuard USB cable, then re-run check_connections.py.",
            )

        loaded = sum(1 for v in last_cal if v > 0.0)
        cal_sum = sum(max(v, 0.0) for v in last_cal)
        state_names = {0: "empty", 1: "sitting", 2: "lying", 3: "starting"}
        state_str = state_names.get(last_state, str(last_state))
        if imu_frames == 0:
            return CheckResult(
                "Pressure Mat (BedGuard)",
                "WARN",
                f"{dev_info.device}: {complete_cycles} mat cycles OK (state={state_str}, loaded={loaded}/20, load={cal_sum:.1f}), but 0 IMU frames{extra}",
                "Check under-mattress IMU cables on the BedGuard controller.",
            )
        return CheckResult(
            "Pressure Mat (BedGuard)",
            "PASS",
            f"{dev_info.device}: {complete_cycles} cycles + {imu_frames} IMU OK (state={state_str}, loaded={loaded}/20, load={cal_sum:.1f}){extra}",
        )
    except Exception as exc:
        return CheckResult(
            "Pressure Mat (BedGuard)",
            "FAIL",
            f"Could not stream from {dev_info.device}: {exc}",
            "Check if another program holds the serial port.",
        )


def check_ur_network(robot_ip: str) -> CheckResult:
    ping_ok = False
    rtt_str = ""
    try:
        proc = subprocess.run(
            ["ping", "-c", "1", "-W", "2", robot_ip],
            capture_output=True,
            text=True,
            timeout=4,
        )
        ping_ok = proc.returncode == 0
        for token in proc.stdout.split():
            if token.startswith("time="):
                rtt_str = token.split("=", 1)[1] + " ms"
                break
    except Exception:
        ping_ok = False

    if not ping_ok:
        return CheckResult(
            "UR10e Ethernet",
            "FAIL",
            f"Cannot ping {robot_ip}",
            f"Check Ethernet cable and laptop static IP 172.16.15.100/24 (`ip addr`).",
        )

    # Also test TCP connection to UR Dashboard Server (port 29999)
    dash_ok = False
    try:
        with socket.create_connection((robot_ip, 29999), timeout=1.5):
            dash_ok = True
    except Exception:
        dash_ok = False

    if dash_ok:
        return CheckResult(
            "UR10e Ethernet",
            "PASS",
            f"Ping {robot_ip} OK ({rtt_str or 'reachable'}) | Dashboard TCP :29999 open",
        )
    return CheckResult(
        "UR10e Ethernet",
        "WARN",
        f"Ping {robot_ip} OK ({rtt_str or 'reachable'}), but Dashboard TCP :29999 unreachable",
        "Ensure the UR10e controller is powered on and booted into PolyScope.",
    )


def _call_service_sync(client, request, timeout_sec: float = 3.0):
    if not client.wait_for_service(timeout_sec=timeout_sec):
        return None, "service unavailable"
    future = client.call_async(request)
    deadline = time.monotonic() + timeout_sec
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    if not future.done() or future.result() is None:
        return None, "timed out"
    return future.result(), ""


def check_ur_ros2(base_frame: str, ee_frame: str, timeout_s: float) -> list[CheckResult]:
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from tf2_ros import Buffer, TransformException, TransformListener
    except ImportError as exc:
        return [
            CheckResult(
                "UR10e ROS 2 Driver",
                "FAIL",
                f"ROS 2 Python packages (rclpy/tf2_ros) not available: {exc}",
                "Run `source /opt/ros/jazzy/setup.bash` (or `humble`) and ensure `.venv` uses `--system-site-packages`.",
            )
        ]

    results: list[CheckResult] = []
    node = None
    executor = None
    inited_here = False

    try:
        if not rclpy.ok():
            rclpy.init()
            inited_here = True

        node = Node("check_connections_probe")
        tf_buffer = Buffer()
        _tf_listener = TransformListener(tf_buffer, node, spin_thread=False)

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        # 1) Check TF (base_link -> tool0)
        trans = None
        last_err = ""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                trans = tf_buffer.lookup_transform(base_frame, ee_frame, rclpy.time.Time())
                break
            except TransformException as exc:
                last_err = str(exc)
                time.sleep(0.05)

        if trans is not None:
            t = trans.transform.translation
            if not all(math.isfinite(v) for v in (t.x, t.y, t.z)):
                results.append(
                    CheckResult(
                        "UR10e ROS 2 TF Pose",
                        "FAIL",
                        f"{base_frame}->{ee_frame} returned non-finite translation ({t.x}, {t.y}, {t.z})",
                        "Check UR10e ROS 2 driver state.",
                    )
                )
            else:
                results.append(
                    CheckResult(
                        "UR10e ROS 2 TF Pose",
                        "PASS",
                        f"{base_frame}->{ee_frame}: x={t.x*1000:.1f} mm, y={t.y*1000:.1f} mm, z={t.z*1000:.1f} mm",
                    )
                )
        else:
            results.append(
                CheckResult(
                    "UR10e ROS 2 TF Pose",
                    "FAIL",
                    f"No TF ({base_frame}->{ee_frame}) within {timeout_s:.1f}s ({last_err})",
                    "Start the UR driver in Terminal 1 (`ros2 launch ur_robot_driver ur_control.launch.py ...`).",
                )
            )

        # 2) Check Dashboard services + read-only robot mode / remote control status
        try:
            from std_srvs.srv import Trigger
            from ur_dashboard_msgs.srv import GetRobotMode, IsInRemoteControl, Load
        except ImportError as exc:
            results.append(
                CheckResult(
                    "UR10e ROS 2 Dashboard",
                    "FAIL",
                    f"ur_dashboard_msgs not available: {exc}",
                    "Install `ros-<distro>-ur-robot-driver` and source ROS 2 setup.bash.",
                )
            )
            return results

        load_cli = node.create_client(Load, "/dashboard_client/load_program")
        play_cli = node.create_client(Trigger, "/dashboard_client/play")
        mode_cli = node.create_client(GetRobotMode, "/dashboard_client/get_robot_mode")
        remote_cli = node.create_client(IsInRemoteControl, "/dashboard_client/is_in_remote_control")
        connect_cli = node.create_client(Trigger, "/dashboard_client/connect")

        load_ready = load_cli.wait_for_service(timeout_sec=1.5)
        play_ready = play_cli.wait_for_service(timeout_sec=1.0)
        if not (load_ready and play_ready):
            results.append(
                CheckResult(
                    "UR10e ROS 2 Dashboard",
                    "FAIL",
                    "Dashboard services (/dashboard_client/load_program, /play) not available",
                    "Ensure `ur_control.launch.py` is running in Terminal 1.",
                )
            )
            return results

        mode_res, mode_err = _call_service_sync(mode_cli, GetRobotMode.Request(), timeout_sec=2.5)
        if mode_res is not None and not mode_res.success and "connected" in (mode_res.answer or "").lower():
            _call_service_sync(connect_cli, Trigger.Request(), timeout_sec=2.5)
            mode_res, mode_err = _call_service_sync(mode_cli, GetRobotMode.Request(), timeout_sec=2.5)

        remote_res, _ = _call_service_sync(remote_cli, IsInRemoteControl.Request(), timeout_sec=2.0)

        mode_txt = (mode_res.answer.strip() if mode_res and mode_res.answer else mode_err or "unknown")
        if remote_res is not None and remote_res.success:
            remote_ok = bool(getattr(remote_res, "remote_control", getattr(remote_res, "in_remote_control", False)))
            remote_txt = "Remote Control=ON" if remote_ok else "Remote Control=OFF (Local mode)"
            if remote_ok:
                results.append(
                    CheckResult(
                        "UR10e ROS 2 Dashboard",
                        "PASS",
                        f"Services ready | {mode_txt} | {remote_txt}",
                    )
                )
            else:
                results.append(
                    CheckResult(
                        "UR10e ROS 2 Dashboard",
                        "WARN",
                        f"Services ready | {mode_txt} | {remote_txt}",
                        "Switch the teach pendant to Remote Control (top-right icon) before auto-running force.urp.",
                    )
                )
        else:
            results.append(
                CheckResult(
                    "UR10e ROS 2 Dashboard",
                    "PASS" if (mode_res and mode_res.success) else "WARN",
                    f"Services ready | mode: {mode_txt}",
                    "" if (mode_res and mode_res.success) else "Ensure pendant is in Remote Control mode.",
                )
            )
    finally:
        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if inited_here and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

    return results


def parse_args():
    parser = argparse.ArgumentParser(
        description="Verify connections for Radar, GSV-86 Force, Pressure Mat, and UR10e (read-only)."
    )
    parser.add_argument("--robot-ip", type=str, default="172.16.15.9", help="UR10e IP (default: 172.16.15.9)")
    parser.add_argument("--gsv-port", type=str, default=None, help="Override GSV-86 serial port")
    parser.add_argument("--gsv-baudrate", type=int, default=230400, help="GSV-86 baudrate (default: 230400)")
    parser.add_argument("--base-frame", type=str, default="base_link", help="ROS 2 base frame (default: base_link)")
    parser.add_argument("--ee-frame", type=str, default="tool0", help="ROS 2 EE frame (default: tool0)")
    parser.add_argument("--timeout", type=float, default=3.0, help="ROS 2 TF lookup timeout in s (default: 3.0)")
    parser.add_argument("--no-radar", action="store_true", help="Skip Ceiling Radar check")
    parser.add_argument("--no-force", action="store_true", help="Skip GSV-86 Force check")
    parser.add_argument("--no-pressure", action="store_true", help="Skip Pressure Mat check")
    parser.add_argument("--no-robot", action="store_true", help="Skip UR10e Ethernet + ROS 2 checks")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    results: list[CheckResult] = []
    gsv_excluded: set[str] = set()

    print("=" * 72)
    print("PRE-TRIAL CONNECTION CHECK (read-only, no robot motion)")
    print("=" * 72)

    if args.no_radar:
        results.append(CheckResult("Ceiling Radar (BGT60TR13C)", "SKIP", "Skipped (--no-radar)"))
    else:
        results.append(check_radar())

    if args.no_force:
        results.append(CheckResult("GSV-86 6-Axis Force", "SKIP", "Skipped (--no-force)"))
    else:
        res, gsv_excluded = check_gsv_force(args.gsv_port, args.gsv_baudrate)
        results.append(res)

    if args.no_pressure:
        results.append(CheckResult("Pressure Mat (BedGuard)", "SKIP", "Skipped (--no-pressure)"))
    else:
        results.append(check_pressure_mat(gsv_excluded))

    if args.no_robot:
        results.append(CheckResult("UR10e Ethernet", "SKIP", "Skipped (--no-robot)"))
        results.append(CheckResult("UR10e ROS 2 Driver", "SKIP", "Skipped (--no-robot)"))
    else:
        results.append(check_ur_network(args.robot_ip))
        results.extend(check_ur_ros2(args.base_frame, args.ee_frame, args.timeout))

    # Print formatted report
    for r in results:
        print(f"[{r.status:<4}] {r.name:<28} | {r.detail}")
        if r.hint:
            print(f"       -> Hint: {r.hint}")

    fails = [r for r in results if r.status == "FAIL"]
    warns = [r for r in results if r.status == "WARN"]
    print("=" * 72)
    if not fails and not warns:
        print("ALL CHECKS PASSED — ready to run `python scripts/record_all_sensors.py`!")
        return 0
    if not fails:
        print(f"PASSED WITH {len(warns)} WARNING(S) — review warnings above before running.")
        return 0
    print(f"{len(fails)} CHECK(S) FAILED, {len(warns)} WARNING(S) — fix the items above first.")
    return 1


if __name__ == "__main__":
    sys.exit(main())

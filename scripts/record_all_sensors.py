#!/usr/bin/env python3
"""
Unified 4-Sensor Synchronized Recorder & Automatic Preprocessor
===============================================================
Starts recording simultaneously on startup for:
  1. Ceiling Radar       (Infineon BGT60TR13C)      -> recordings/radar_recordings/
  2. Pressure Mat + IMUs (BedGuard via UDP/Serial)  -> recordings/mat_recordings/
  3. UR10e EE Position   (ROS 2 TF: base_link->tool0)-> recordings/force_recordings/
  4. 6-Axis Force/Torque (ME GSV-86 serial)         -> recordings/force_recordings/

Live Keyboard Controls:
  [p]            : Mark PUSH_START across all sensors (and auto-start Mat if idle)
  [l]            : Mark LANDED_FLOOR
  [SPACE] or [s] : Mark SYNC_TAP
  [b]            : Mark ON_BED_STATIC
  [r]            : Mark RESET
  [m]            : Start Pressure Mat recording manually if idle
  [q] or Ctrl+C  : Stop ALL sensors, save raw recordings, and automatically run
                   EE pose & GSV force preprocessing (time shift -> 0, m -> mm).

This script is completely standalone and does not modify any existing scripts.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import json
import os
import re
import select
import socket
import sys
import threading
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

RADAR_REC_DIR = PROJECT_ROOT / "recordings" / "radar_recordings"
PRESSURE_REC_DIR = PROJECT_ROOT / "recordings" / "mat_recordings"
FORCE_REC_DIR = PROJECT_ROOT / "recordings" / "force_recordings"
PRESSURE_SRC_DIR = PROJECT_ROOT / "pressure_sensor" / "PlottingScriptTUM" / "src"

try:
    import msvcrt
    HAS_MSVCRT = True
except ImportError:
    HAS_MSVCRT = False
    import termios
    import tty

KEY_LABELS = {
    " ": "SYNC_TAP",
    "s": "SYNC_TAP",
    "p": "PUSH_START",
    "f": "FALLING",
    "l": "LANDED_FLOOR",
    "b": "ON_BED_STATIC",
    "r": "RESET",
}


# ---------------------------------------------------------------------------
# Non-blocking single-key poller (Windows + Linux/macOS)
# ---------------------------------------------------------------------------

class TerminalKeyPoller:
    def __init__(self):
        self.old_settings = None
        if not HAS_MSVCRT and sys.stdin.isatty():
            try:
                self.old_settings = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin.fileno())
            except Exception:
                self.old_settings = None

    def poll(self):
        if HAS_MSVCRT:
            if msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):
                    if msvcrt.kbhit():
                        msvcrt.getwch()
                    return None
                return ch.lower()
            return None
        if self.old_settings is not None:
            rlist, _, _ = select.select([sys.stdin], [], [], 0)
            if rlist:
                return sys.stdin.read(1).lower()
        return None

    def restore(self):
        if self.old_settings is not None:
            try:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
            except Exception:
                pass
            self.old_settings = None


# ---------------------------------------------------------------------------
# 1. Pressure Mat Bridge (UDP to oob_plotter.py or direct USB serial)
# ---------------------------------------------------------------------------

class PressureMatSyncBridge:
    def __init__(self, enabled: bool = True, rec_dir: Path | None = None, exclude_ports: set[str] | None = None):
        self.enabled = enabled
        self.rec_dir = str(rec_dir or PRESSURE_REC_DIR)
        self.exclude_ports = {os.path.realpath(p) for p in (exclude_ports or set()) if p}
        self.sock = None
        self.bsh = None
        self.direct_thread = None
        self.is_recording = False
        self.frame_path = None
        self.imu_path = None
        self.start_utc_s = None
        self.start_elapsed_s = None

        if not self.enabled:
            return
        os.makedirs(self.rec_dir, exist_ok=True)
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.bind(("127.0.0.1", 50556))
            self.sock.setblocking(False)
        except Exception:
            self.sock = None

    def _send_plotter_cmd(self, cmd: str, event_label: str = "") -> dict:
        if self.sock is None:
            return {}
        try:
            payload = {"cmd": cmd, "directory": self.rec_dir}
            if event_label:
                payload["event_label"] = event_label
            self.sock.sendto(json.dumps(payload).encode("utf-8"), ("127.0.0.1", 50555))
            rlist, _, _ = select.select([self.sock], [], [], 0.15)
            if rlist:
                data, _ = self.sock.recvfrom(4096)
                msg = json.loads(data.decode("utf-8"))
                if "recording" in msg:
                    self.is_recording = bool(msg["recording"])
                    self.frame_path = msg.get("frame_path") or self.frame_path
                    self.imu_path = msg.get("imu_path") or self.imu_path
                    return msg
        except Exception:
            pass
        return {}

    def start_direct_serial_if_needed(self):
        if not self.enabled:
            return
        reply = self._send_plotter_cmd("PING")
        if reply.get("ok"):
            print(f"[Pressure Mat] Connected to live oob_plotter.py GUI (recording={self.is_recording})")
            return

        if str(PRESSURE_SRC_DIR) not in sys.path:
            sys.path.insert(0, str(PRESSURE_SRC_DIR))
        try:
            from oob_serial_base import list_ports
            non_radar_ports = [
                p.device
                for p in list_ports.comports()
                if getattr(p, "vid", None) not in (None, 0x058B)
                and "ifx" not in (p.description or "").lower()
                and "infineon" not in (getattr(p, "manufacturer", "") or "").lower()
                and os.path.realpath(p.device) not in self.exclude_ports
            ]
            if non_radar_ports:
                import oob_serial_handler_simple as bsh
                self.bsh = bsh
                self.bsh.current_serial_port = non_radar_ports[0]
                self.bsh.stop_serial_event.clear()
                self.direct_thread = threading.Thread(target=self.bsh.serial_reader, daemon=True)
                self.direct_thread.start()
                print(f"[Pressure Mat] Direct USB connection opened on {non_radar_ports[0]}")
            else:
                print("[Pressure Mat] No BedGuard serial port detected (and oob_plotter.py not running).")
        except Exception as exc:
            print(f"[Pressure Mat] Direct serial init skipped: {exc}")

    def start_recording(self, elapsed_s: float, event_label: str = "") -> bool:
        if not self.enabled or self.is_recording:
            return False
        now_utc = time.time()
        reply = self._send_plotter_cmd("START", event_label=event_label)
        if reply.get("ok"):
            self.start_utc_s = now_utc
            self.start_elapsed_s = round(elapsed_s, 6)
            return True
        if self.bsh is not None and not self.bsh.recorder.is_recording:
            self.bsh.recorder.start(self.rec_dir)
            if event_label:
                self.bsh.recorder.mark_event(event_label)
            self.is_recording = True
            self.frame_path = os.path.abspath(self.bsh.recorder.frame_path)
            self.imu_path = os.path.abspath(self.bsh.recorder.imu_path)
            self.start_utc_s = now_utc
            self.start_elapsed_s = round(elapsed_s, 6)
            return True
        return False

    def mark_event(self, label: str):
        if not self.enabled or not self.is_recording:
            return
        if self.bsh is not None and self.bsh.recorder.is_recording:
            self.bsh.recorder.mark_event(label)
        else:
            self._send_plotter_cmd("MARK", event_label=label)

    def poll_remote_event(self):
        if self.sock is None:
            return None
        try:
            data, _ = self.sock.recvfrom(4096)
            msg = json.loads(data.decode("utf-8"))
            if msg.get("frame_path"):
                self.is_recording = True
                self.frame_path = msg["frame_path"]
                if self.start_utc_s is None:
                    self.start_utc_s = time.time()
            return msg.get("event_key")
        except Exception:
            return None

    def stop_recording(self):
        if not self.enabled:
            return
        if self.is_recording:
            self._send_plotter_cmd("STOP")
        if self.bsh is not None:
            if self.bsh.recorder.is_recording:
                self.bsh.recorder.stop()
            self.bsh.stop_serial_event.set()
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# 2. UR10e End-Effector Pose Recorder (ROS 2 TF2)
# ---------------------------------------------------------------------------

class EEPoseRecorder:
    def __init__(
        self,
        csv_path: Path,
        enabled: bool = True,
        rate_hz: float = 50.0,
        base_frame: str = "base_link",
        ee_frame: str = "tool0",
        dedup: bool = False,
    ):
        self.csv_path = csv_path
        self.enabled = enabled
        self.period = 1.0 / rate_hz
        self.base_frame = base_frame
        self.ee_frame = ee_frame
        self.dedup = dedup

        self.active = False
        self.row_count = 0
        self.start_utc_s = None
        self.start_elapsed_s = None

        self._stop_event = threading.Event()
        self._rclpy = None
        self._node = None
        self._executor = None
        self._spin_thread = None
        self._log_thread = None
        self._csv_file = None
        self._writer = None
        self._tf_buffer = None
        self._tf_listener = None

    def start(self, t0_perf: float) -> bool:
        if not self.enabled:
            return False
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from tf2_ros import Buffer, TransformException, TransformListener
        except ImportError as exc:
            print(f"[UR10e Pose] ROS 2 (rclpy/tf2_ros) not available: {exc}")
            return False

        self._rclpy = rclpy
        self._TransformException = TransformException
        if not rclpy.ok():
            rclpy.init()

        self._node = Node("record_all_ee_pose")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self._node, spin_thread=False)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()

        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        self._csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._csv_file)
        self._writer.writerow(["stamp_sec", "x", "y", "z", "qx", "qy", "qz", "qw"])
        self._csv_file.flush()

        self.start_utc_s = time.time()
        self.start_elapsed_s = round(time.perf_counter() - t0_perf, 6)
        self.active = True
        self._log_thread = threading.Thread(target=self._record_loop, daemon=True)
        self._log_thread.start()
        print(f"[UR10e Pose] Started recording ({self.base_frame} -> {self.ee_frame}) -> {self.csv_path}")
        return True

    def _record_loop(self):
        next_tick = time.monotonic()
        last_stamp = None
        while not self._stop_event.is_set():
            try:
                trans = self._tf_buffer.lookup_transform(
                    self.base_frame, self.ee_frame, self._rclpy.time.Time()
                )
                stamp = trans.header.stamp.sec + trans.header.stamp.nanosec * 1e-9
                if not self.dedup or stamp != last_stamp:
                    t = trans.transform.translation
                    q = trans.transform.rotation
                    self._writer.writerow([f"{stamp:.6f}", t.x, t.y, t.z, q.x, q.y, q.z, q.w])
                    self.row_count += 1
                    last_stamp = stamp
            except self._TransformException as ex:
                self._node.get_logger().warn(
                    f"Waiting for TF ({self.base_frame} -> {self.ee_frame}): {ex}",
                    throttle_duration_sec=3.0,
                )

            next_tick += self.period
            sleep_time = next_tick - time.monotonic()
            if sleep_time > 0:
                self._stop_event.wait(sleep_time)
            else:
                next_tick = time.monotonic()

    def _call_service_sync(self, client, request, srv_name: str, timeout_sec: float = 8.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError(f"Service {srv_name} not available after {timeout_sec}s")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline and not self._stop_event.is_set():
            time.sleep(0.02)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"Service call to {srv_name} timed out")
        return future.result()

    def trigger_urp_async(self, urp_filename: str, delay_s: float = 1.0, on_started=None) -> None:
        """Load and play a URP program in a background thread after delay_s baseline."""
        if not self.active or self._node is None:
            print("[UR10e Robot] Skipping auto-run (ROS 2 pose node not active).")
            return

        def _worker():
            try:
                from std_srvs.srv import Trigger
                from ur_dashboard_msgs.srv import Load
            except ImportError as exc:
                print(f"\n[UR10e Robot] Dashboard service messages not available: {exc}")
                return

            if delay_s > 0:
                self._stop_event.wait(delay_s)
            if self._stop_event.is_set():
                return

            try:
                connect_cli = self._node.create_client(Trigger, "/dashboard_client/connect")
                load_cli = self._node.create_client(Load, "/dashboard_client/load_program")
                play_cli = self._node.create_client(Trigger, "/dashboard_client/play")

                load_req = Load.Request()
                load_req.filename = urp_filename
                load_res = self._call_service_sync(load_cli, load_req, "/dashboard_client/load_program")
                if not load_res.success and "connected" in (load_res.answer or "").lower():
                    print("\n[UR10e Robot] Reconnecting dashboard client...")
                    self._call_service_sync(connect_cli, Trigger.Request(), "/dashboard_client/connect")
                    load_res = self._call_service_sync(load_cli, load_req, "/dashboard_client/load_program")

                if not load_res.success:
                    print(f"\n[UR10e Robot] Failed to load '{urp_filename}': {load_res.answer}")
                    return

                play_utc = time.time()
                play_perf = time.perf_counter()
                play_res = self._call_service_sync(play_cli, Trigger.Request(), "/dashboard_client/play")
                if not play_res.success:
                    print(f"\n[UR10e Robot] Failed to play '{urp_filename}': {play_res.message}")
                    return

                print(f"\n>>> [UR10e ROBOT] Started '{urp_filename}' ({play_res.message})")
                if on_started is not None:
                    on_started(play_utc, play_perf)
            except Exception as exc:
                print(f"\n[UR10e Robot] Auto-run error: {exc}")

        threading.Thread(target=_worker, daemon=True).start()

    def stop(self):
        if not self.active:
            return
        self._stop_event.set()
        if self._log_thread is not None and self._log_thread.is_alive():
            self._log_thread.join(timeout=2.0)
        if self._csv_file is not None:
            self._csv_file.flush()
            self._csv_file.close()
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if self._rclpy is not None and self._rclpy.ok():
            try:
                self._rclpy.shutdown()
            except Exception:
                pass
        self.active = False


# ---------------------------------------------------------------------------
# 3. GSV-86 6-Axis Force/Torque Recorder
# ---------------------------------------------------------------------------

class GSVForceRecorder:
    def __init__(
        self,
        csv_path: Path,
        enabled: bool = True,
        port: str = "/dev/ttyACM0",
        baudrate: int = 230400,
        dedup: bool = True,
    ):
        self.csv_path = csv_path
        self.enabled = enabled
        self.port = port
        self.baudrate = baudrate
        self.dedup = dedup

        self.active = False
        self.row_count = 0
        self.start_utc_s = None
        self.start_elapsed_s = None

        self._dev = None
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._csv_file = None
        self._writer = None
        self._t0_perf = None

    def _read_six_channels(self):
        with self._lock:
            if self._dev is None:
                return None
            measurement = self._dev.ReadValue()

        if measurement is None or getattr(measurement, "data", None) is None:
            return None

        getters = [getattr(measurement, f"getChannel{i}", None) for i in range(1, 7)]
        if not all(callable(g) for g in getters):
            raise AttributeError("Could not find getChannel1..getChannel6 on measurement object.")
        try:
            return [g() for g in getters]
        except TypeError:
            return None

    def start(self, t0_perf: float) -> bool:
        if not self.enabled:
            return False
        try:
            from gsv86lib import gsv86
        except ImportError as exc:
            print(f"[GSV Force] gsv86lib not available: {exc}")
            return False

        try:
            with self._lock:
                self._dev = gsv86(self.port, self.baudrate)
                self._dev.StartTransmission()
                time.sleep(0.05)
        except Exception as exc:
            print(f"[GSV Force] Failed to open {self.port} @ {self.baudrate}: {exc}")
            self._dev = None
            return False

        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        self._csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._csv_file)
        self._writer.writerow(["host_time_sec", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6"])
        self._csv_file.flush()

        self._t0_perf = t0_perf
        self.start_utc_s = time.time()
        self.start_elapsed_s = round(time.perf_counter() - t0_perf, 6)
        self.active = True
        self._thread = threading.Thread(target=self._record_loop, daemon=True)
        self._thread.start()
        print(f"[GSV Force] Started recording ({self.port} @ {self.baudrate}) -> {self.csv_path}")
        return True

    def _record_loop(self):
        prev_values = None
        while not self._stop_event.is_set():
            try:
                ch_values = self._read_six_channels()
                if ch_values is not None:
                    if not self.dedup or ch_values != prev_values:
                        now_rel = time.perf_counter() - self._t0_perf
                        self._writer.writerow([f"{now_rel:.6f}", *ch_values])
                        self.row_count += 1
                        prev_values = ch_values
                    else:
                        time.sleep(0.001)
                else:
                    time.sleep(0.002)
            except Exception as exc:
                print(f"\n[GSV Force] Read warning: {exc}")
                time.sleep(0.01)

    def stop(self):
        if not self.active:
            return
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

        with self._lock:
            if self._dev is not None:
                try:
                    self._dev.stopCSVrecording()
                except Exception:
                    pass
                try:
                    if hasattr(self._dev, "StopTransmission"):
                        self._dev.StopTransmission()
                except Exception:
                    pass
                self._dev = None

        if self._csv_file is not None:
            self._csv_file.flush()
            self._csv_file.close()
        self.active = False


# ---------------------------------------------------------------------------
# 4. Automatic Preprocessing (matches ROS2_UR10/code/data_process.py)
# ---------------------------------------------------------------------------

def preprocess_ee_and_force(ee_raw_path: Path, gsv_raw_path: Path) -> tuple[Path | None, Path | None]:
    """
    Preprocesses recorded EE pose & GSV force CSVs in recordings/force_recordings/:
      - EE pose: shifts stamp_sec to start at 0.0 and converts x, y, z from m -> mm.
      - GSV force: shifts host_time_sec to start at 0.0.
    Saves *_processed_*.csv next to the raw files without modifying originals.
    """
    ee_proc_path = None
    gsv_proc_path = None

    if ee_raw_path.exists():
        with ee_raw_path.open("r", newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        if rows:
            t0 = float(rows[0]["stamp_sec"])
            if ee_raw_path.name.startswith("ee_pose_log_"):
                ee_proc_name = ee_raw_path.name.replace("ee_pose_log_", "ee_pose_log_processed_", 1)
            else:
                ee_proc_name = ee_raw_path.name.replace("ee_pose_", "ee_pose_processed_", 1)
            ee_proc_path = ee_raw_path.with_name(ee_proc_name)
            with ee_proc_path.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["stamp_sec", "x", "y", "z", "qx", "qy", "qz", "qw"])
                for r in rows:
                    w.writerow([
                        float(r["stamp_sec"]) - t0,
                        float(r["x"]) * 1000.0,
                        float(r["y"]) * 1000.0,
                        float(r["z"]) * 1000.0,
                        float(r["qx"]),
                        float(r["qy"]),
                        float(r["qz"]),
                        float(r["qw"]),
                    ])
            print(f"[Preprocess] Saved EE Pose   -> {ee_proc_path} ({len(rows)} rows)")
        else:
            print(f"[Preprocess] Skipped empty EE pose file: {ee_raw_path}")

    if gsv_raw_path.exists():
        with gsv_raw_path.open("r", newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        if rows:
            t0 = float(rows[0]["host_time_sec"])
            gsv_proc_path = gsv_raw_path.with_name(gsv_raw_path.name.replace("gsv_six_axis_", "gsv_six_axis_processed_", 1))
            with gsv_proc_path.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["host_time_sec", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6"])
                for r in rows:
                    w.writerow([
                        float(r["host_time_sec"]) - t0,
                        float(r["ch1"]),
                        float(r["ch2"]),
                        float(r["ch3"]),
                        float(r["ch4"]),
                        float(r["ch5"]),
                        float(r["ch6"]),
                    ])
            print(f"[Preprocess] Saved GSV Force -> {gsv_proc_path} ({len(rows)} rows)")
        else:
            print(f"[Preprocess] Skipped empty GSV force file: {gsv_raw_path}")

    return ee_proc_path, gsv_proc_path


def _detect_gsv_port(fallback: str = "/dev/ttyACM0") -> str:
    """Auto-detect ME-Messsysteme GSV-8 serial port via /dev/serial/by-id/."""
    by_id = Path("/dev/serial/by-id")
    if by_id.is_dir():
        for p in sorted(by_id.iterdir()):
            name = p.name.lower()
            if "gsv" in name or "me-messsysteme" in name:
                return str(p)
    return fallback


# ---------------------------------------------------------------------------
# CLI & Main Loop
# ---------------------------------------------------------------------------

def parse_args():
    parser = argparse.ArgumentParser(
        description="Simultaneously record Radar + Pressure Mat + UR10e EE Pose + GSV 6-Axis Force."
    )
    parser.add_argument("-t", "--tag", type=str, default="trial", help="Trial name/tag (default: trial)")
    parser.add_argument("-d", "--duration", type=float, default=10.0, help="Auto-stop recording duration in seconds (default: 10.0; 0 = run until 'q' or Ctrl+C)")
    parser.add_argument("-n", "--nframes", type=int, default=0, help="Radar frame limit (0 = unlimited)")
    parser.add_argument("-f", "--frate", type=float, default=20.0, help="Radar frame rate in Hz (default: 20.0)")
    parser.add_argument("--max-range", type=float, default=3.84, help="Radar max range in meters (default: 3.84)")
    parser.add_argument("--range-res", type=float, default=0.06, help="Radar range resolution in meters (default: 0.06)")
    parser.add_argument("--max-speed", type=float, default=4.0, help="Radar max radial speed in m/s (default: 4.0)")
    parser.add_argument("--speed-res", type=float, default=0.125, help="Radar speed resolution in m/s (default: 0.125)")
    parser.add_argument("--ceiling-height", type=float, default=2.5, help="Radar height above floor in m (default: 2.5)")

    # Output directories (per-trial folder by default: recordings/Trial<N>_<YYYYMMDD_HHMMSS>/{radar,mat,force,dummy}/)
    parser.add_argument(
        "--trial-dir",
        type=Path,
        default=None,
        help="Per-trial root directory (default: recordings/Trial<N>_<YYYYMMDD_HHMMSS>)",
    )
    parser.add_argument(
        "--trial-num",
        type=int,
        default=None,
        help="Explicit trial number N for Trial<N>_<YYYYMMDD_HHMMSS> (default: auto-increment)",
    )
    parser.add_argument("--radar-dir", type=Path, default=None, help="Override radar output directory")
    parser.add_argument("--mat-dir", type=Path, default=None, help="Override pressure mat output directory")
    parser.add_argument("--force-dir", type=Path, default=None, help="Override EE pose & force output directory")

    # UR10e & GSV options
    parser.add_argument(
        "--gsv-port",
        type=str,
        default=None,
        help="GSV-86 serial port (default: auto-detect *GSV* in /dev/serial/by-id/, fallback /dev/ttyACM0)",
    )
    parser.add_argument("--gsv-baudrate", type=int, default=230400, help="GSV-86 baudrate (default: 230400)")
    parser.add_argument("--pose-rate-hz", type=float, default=50.0, help="UR10e TF logging rate in Hz (default: 50.0)")
    parser.add_argument("--base-frame", type=str, default="base_link", help="ROS 2 base frame (default: base_link)")
    parser.add_argument("--ee-frame", type=str, default="tool0", help="ROS 2 end-effector frame (default: tool0)")
    parser.add_argument("--keep-gsv-duplicates", action="store_true", help="Log all raw GSV polls instead of only new updates")

    # Sensor & robot execution toggles
    parser.add_argument(
        "--urp",
        type=str,
        default="MRBE_team_project/force.urp",
        help="UR10e program to auto-load and play on startup (default: MRBE_team_project/force.urp)",
    )
    parser.add_argument(
        "--baseline-s",
        type=float,
        default=1.0,
        help="Resting baseline seconds to record before starting the robot push (default: 1.0)",
    )
    parser.add_argument("--no-robot-run", action="store_true", help="Record only — do not auto-play the UR10e program")
    parser.add_argument("--no-pressure", action="store_true", help="Disable pressure mat recording")
    parser.add_argument("--no-pose", action="store_true", help="Disable UR10e ROS 2 pose recording")
    parser.add_argument("--no-force", action="store_true", help="Disable GSV-86 force sensor recording")
    parser.add_argument("--no-preprocess", action="store_true", help="Skip automatic preprocessing on stop")
    parser.add_argument("--notes", type=str, default="", help="Optional trial notes")
    return parser.parse_args()


def _check_csv_file(path: Path | str | None) -> tuple[bool, str]:
    """Verify a CSV file exists, is non-empty, and has at least 1 data row beyond the header."""
    if not path:
        return False, "MISSING (no file created)"
    p = Path(path)
    if not p.exists():
        return False, f"MISSING ({p.name})"
    size_bytes = p.stat().st_size
    if size_bytes == 0:
        return False, f"EMPTY (0 bytes) — {p.name}"
    try:
        with p.open("r", encoding="utf-8", errors="replace") as f:
            non_empty_lines = sum(1 for line in f if line.strip())
    except Exception as exc:
        return False, f"UNREADABLE ({exc}) — {p.name}"
    if non_empty_lines == 0:
        return False, f"EMPTY (0 lines) — {p.name}"
    if non_empty_lines == 1:
        return False, f"HEADER ONLY (0 data rows) — {p.name}"
    data_rows = non_empty_lines - 1
    return True, f"{data_rows} data rows ({size_bytes / 1024:.1f} KB) — {p.name}"


def verify_recorded_data(
    *,
    npz_path: Path,
    total_frames: int,
    check_pressure: bool,
    pressure_frame_path: str | None,
    pressure_imu_path: str | None,
    check_pose: bool,
    ee_raw_path: Path,
    ee_proc_path: Path | None,
    check_force: bool,
    gsv_raw_path: Path,
    gsv_proc_path: Path | None,
    check_preprocess: bool,
) -> bool:
    """Print a post-recording integrity check verifying no file is missing, empty, or header-only."""
    checks: list[tuple[str, bool, str]] = []

    # 1. Radar
    if npz_path.exists() and npz_path.stat().st_size > 0 and total_frames > 0:
        checks.append((
            "Radar (.npz)",
            True,
            f"{total_frames} frames ({npz_path.stat().st_size / (1024 * 1024):.2f} MB) — {npz_path.name}",
        ))
    else:
        checks.append(("Radar (.npz)", False, f"EMPTY/MISSING ({total_frames} frames)"))

    # 2. Pressure Mat + IMU
    if check_pressure:
        ok, msg = _check_csv_file(pressure_frame_path)
        checks.append(("Pressure Mat", ok, msg))
        ok_imu, msg_imu = _check_csv_file(pressure_imu_path)
        checks.append(("Pressure IMU", ok_imu, msg_imu))

    # 3. UR10e EE Pose
    if check_pose:
        ok, msg = _check_csv_file(ee_raw_path)
        checks.append(("EE Pose (raw)", ok, msg))
        if check_preprocess:
            ok_p, msg_p = _check_csv_file(ee_proc_path)
            checks.append(("EE Pose (proc)", ok_p, msg_p))

    # 4. GSV-86 Force
    if check_force:
        ok, msg = _check_csv_file(gsv_raw_path)
        checks.append(("GSV Force (raw)", ok, msg))
        if check_preprocess:
            ok_p, msg_p = _check_csv_file(gsv_proc_path)
            checks.append(("GSV Force (proc)", ok_p, msg_p))

    all_ok = all(ok for _, ok, _ in checks)
    print("\n" + "=" * 72)
    print("POST-RECORDING DATA CHECK")
    print("-" * 72)
    for label, ok, msg in checks:
        status = "OK  " if ok else "FAIL"
        print(f"  [{status}] {label:<17}: {msg}")
    print("-" * 72)
    if all_ok:
        print("  RESULT: ALL ENABLED SENSORS RECORDED VALID DATA.")
    else:
        failed = [label for label, ok, _ in checks if not ok]
        print(f"  WARNING: CHECK FAILED FOR -> {', '.join(failed)}")
        print("  (One or more files are missing, empty, or contain only a header row!)")
    print("=" * 72)
    return all_ok


def main():
    args = parse_args()

    # Lazy import radar SDK + numpy so --help works anywhere
    import numpy as np
    from ifxradarsdk import get_version_full
    from ifxradarsdk.fmcw import DeviceFmcw
    from ifxradarsdk.fmcw.types import (
        FmcwMetrics,
        FmcwSimpleSequenceConfig,
        create_dict_from_sequence,
    )

    start_dt = datetime.datetime.now(datetime.timezone.utc)
    local_ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    timestamp_str = local_ts
    base_name = f"{timestamp_str}_{args.tag}"

    if args.trial_dir is not None:
        trial_dir = args.trial_dir if args.trial_dir.is_absolute() else (PROJECT_ROOT / args.trial_dir)
    else:
        recordings_root = PROJECT_ROOT / "recordings"
        if args.trial_num is not None:
            trial_num = args.trial_num
        else:
            existing_nums = []
            if recordings_root.is_dir():
                for d in recordings_root.iterdir():
                    if d.is_dir():
                        m = re.match(r"^Trial(\d+)_", d.name, re.IGNORECASE)
                        if m:
                            existing_nums.append(int(m.group(1)))
            trial_num = max(existing_nums, default=0) + 1
        trial_dir = recordings_root / f"Trial{trial_num}_{local_ts}"

    radar_dir = (args.radar_dir if args.radar_dir.is_absolute() else (PROJECT_ROOT / args.radar_dir)) if args.radar_dir else (trial_dir / "radar")
    mat_dir = (args.mat_dir if args.mat_dir.is_absolute() else (PROJECT_ROOT / args.mat_dir)) if args.mat_dir else (trial_dir / "mat")
    force_dir = (args.force_dir if args.force_dir.is_absolute() else (PROJECT_ROOT / args.force_dir)) if args.force_dir else (trial_dir / "force")
    dummy_dir = trial_dir / "dummy"

    radar_dir.mkdir(parents=True, exist_ok=True)
    mat_dir.mkdir(parents=True, exist_ok=True)
    force_dir.mkdir(parents=True, exist_ok=True)
    dummy_dir.mkdir(parents=True, exist_ok=True)
    (dummy_dir / ".gitkeep").touch()

    npz_path = radar_dir / f"{base_name}.npz"
    json_path = radar_dir / f"{base_name}_meta.json"
    ee_raw_path = force_dir / f"ee_pose_{timestamp_str}.csv"
    gsv_raw_path = force_dir / f"gsv_six_axis_{timestamp_str}.csv"

    gsv_port = args.gsv_port or _detect_gsv_port()
    args.gsv_port = gsv_port
    gsv_excluded = {gsv_port}
    try:
        gsv_excluded.add(str(Path(gsv_port).resolve()))
    except Exception:
        pass

    # Prepare Pressure Mat bridge (exclude GSV port so direct serial never collides with GSV-86)
    pressure_bridge = PressureMatSyncBridge(
        enabled=not args.no_pressure,
        rec_dir=mat_dir,
        exclude_ports=gsv_excluded,
    )
    pressure_bridge.start_direct_serial_if_needed()

    pose_rec = EEPoseRecorder(
        csv_path=ee_raw_path,
        enabled=not args.no_pose,
        rate_hz=args.pose_rate_hz,
        base_frame=args.base_frame,
        ee_frame=args.ee_frame,
    )
    force_rec = GSVForceRecorder(
        csv_path=gsv_raw_path,
        enabled=not args.no_force,
        port=args.gsv_port,
        baudrate=args.gsv_baudrate,
        dedup=not args.keep_gsv_duplicates,
    )

    with DeviceFmcw() as device:
        sdk_version = get_version_full()
        sensor_type = str(device.get_sensor_type())
        board_uuid = device.get_board_uuid()
        sensor_info = device.get_sensor_information()
        num_rx_antennas = sensor_info["num_rx_antennas"]

        metrics = FmcwMetrics(
            range_resolution_m=args.range_res,
            max_range_m=args.max_range,
            max_speed_m_s=args.max_speed,
            speed_resolution_m_s=args.speed_res,
            center_frequency_Hz=60_500_000_000,
        )
        sequence = device.create_simple_sequence(FmcwSimpleSequenceConfig())
        sequence.loop.repetition_time_s = 1.0 / args.frate
        chirp_loop = sequence.loop.sub_sequence.contents
        device.sequence_from_metrics(metrics, chirp_loop)

        chirp = chirp_loop.loop.sub_sequence.contents.chirp
        chirp.sample_rate_Hz = 2_000_000
        chirp.rx_mask = (1 << num_rx_antennas) - 1
        chirp.tx_mask = 1
        chirp.tx_power_level = 31
        chirp.if_gain_dB = 33
        chirp.lp_cutoff_Hz = 500000
        chirp.hp_cutoff_Hz = 80000
        device.set_acquisition_sequence(sequence)

        actual_metrics = device.metrics_from_sequence(chirp_loop)
        seq_dict = create_dict_from_sequence(sequence)
        num_chirps = int(chirp_loop.loop.num_repetitions)
        num_samples = int(chirp.num_samples)
        prt_s = float(chirp_loop.loop.repetition_time_s)
        bandwidth_hz = abs(float(chirp.end_frequency_Hz) - float(chirp.start_frequency_Hz))

        print("=" * 72)
        print(f"4-SENSOR UNIFIED RECORDER | Trial: {base_name}")
        print(f"Radar SDK : {sdk_version} | {sensor_type} ({num_rx_antennas} RX, {num_chirps} chirps, {num_samples} samples)")
        print(f"Outputs   :")
        print(f"  Radar -> {npz_path}")
        print(f"  Mat   -> {mat_dir}")
        print(f"  Pose  -> {ee_raw_path}")
        print(f"  Force -> {gsv_raw_path}")
        print("-" * 72)
        print("LIVE EVENT KEYS:")
        print("  [p]            : Mark PUSH_START across all sensors")
        print("  [l]            : Mark LANDED_FLOOR")
        print("  [SPACE] or [s] : Mark SYNC_TAP")
        print("  [b] / [r]      : Mark ON_BED_STATIC / RESET")
        print("  [q] or Ctrl+C  : Stop ALL sensors, save, and preprocess")
        print("=" * 72)

        frames_list = []
        frame_indices = []
        timestamps_utc_s = []
        timestamps_perf_s = []
        events = []

        # Master clock shared across all 4 sensors
        t0_utc = time.time()
        t0_perf = time.perf_counter()
        frame_idx = 0

        # Start all 3 companion sensors immediately on launch
        if pressure_bridge.start_recording(0.0):
            print(f">>> [PRESSURE MAT] Started recording -> {pressure_bridge.frame_path}")
        pose_rec.start(t0_perf)
        force_rec.start(t0_perf)

        # Auto-load & play UR10e program after resting baseline (non-blocking)
        if not args.no_robot_run and pose_rec.active:
            def _on_robot_started(ev_utc=None, ev_perf_abs=None):
                ev_utc = ev_utc if ev_utc is not None else time.time()
                ev_perf = (ev_perf_abs if ev_perf_abs is not None else time.perf_counter()) - t0_perf
                pressure_bridge.mark_event("ROBOT_PLAY")
                events.append({
                    "label": "ROBOT_PLAY",
                    "key": "auto",
                    "frame_idx": frame_idx,
                    "timestamp_utc_s": ev_utc,
                    "timestamp_iso": datetime.datetime.fromtimestamp(
                        ev_utc, tz=datetime.timezone.utc
                    ).isoformat(),
                    "elapsed_s": round(ev_perf, 6),
                })

            print(f">>> [UR10e ROBOT] Will auto-play '{args.urp}' after {args.baseline_s:.1f}s resting baseline...")
            pose_rec.trigger_urp_async(args.urp, delay_s=args.baseline_s, on_started=_on_robot_started)

        poller = TerminalKeyPoller()

        try:
            while True:
                if args.duration > 0 and (time.perf_counter() - t0_perf) >= args.duration:
                    print(f"\nReached recording duration ({args.duration:.1f}s) -> stopping all sensors...")
                    break
                if args.nframes > 0 and frame_idx >= args.nframes:
                    print(f"\nReached requested frame count ({args.nframes}).")
                    break

                key = poller.poll() or pressure_bridge.poll_remote_event()
                if key is not None:
                    if key == "q":
                        print("\n'q' pressed -> stopping all sensors...")
                        break
                    elif key == "m":
                        ev_perf = time.perf_counter() - t0_perf
                        if pressure_bridge.start_recording(ev_perf):
                            print(f"\n>>> [PRESSURE MAT] Started at t={ev_perf:7.3f}s -> {pressure_bridge.frame_path}")
                    elif key in KEY_LABELS:
                        ev_utc = time.time()
                        ev_perf = time.perf_counter() - t0_perf
                        label = KEY_LABELS[key]

                        if key == "p" and not pressure_bridge.is_recording:
                            pressure_bridge.start_recording(ev_perf, event_label=label)
                        else:
                            pressure_bridge.mark_event(label)

                        ev_entry = {
                            "label": label,
                            "key": key,
                            "frame_idx": frame_idx,
                            "timestamp_utc_s": ev_utc,
                            "timestamp_iso": datetime.datetime.fromtimestamp(
                                ev_utc, tz=datetime.timezone.utc
                            ).isoformat(),
                            "elapsed_s": round(ev_perf, 6),
                        }
                        events.append(ev_entry)
                        print(
                            f"\n>>> [EVENT] {label:<14} | frame={frame_idx:<5} | "
                            f"elapsed={ev_perf:7.3f}s | utc={ev_utc:.6f}"
                        )

                frame_contents = device.get_next_frame()
                t_utc = time.time()
                t_perf = time.perf_counter() - t0_perf

                cube = np.array(frame_contents[0], dtype=np.float32, copy=True)
                frames_list.append(cube)
                frame_indices.append(frame_idx)
                timestamps_utc_s.append(t_utc)
                timestamps_perf_s.append(t_perf)

                if frame_idx % 10 == 0:
                    fps_est = (frame_idx + 1) / max(t_perf, 1e-6)
                    m_tag = "REC" if pressure_bridge.is_recording else "off"
                    p_tag = f"{pose_rec.row_count}" if pose_rec.active else "off"
                    f_tag = f"{force_rec.row_count}" if force_rec.active else "off"
                    sys.stdout.write(
                        f"\rRadar frame {frame_idx:<5} | t={t_perf:6.1f}s | {fps_est:4.1f} Hz | "
                        f"events={len(events)} | mat={m_tag} | pose={p_tag} | force={f_tag}"
                    )
                    sys.stdout.flush()

                frame_idx += 1

        except KeyboardInterrupt:
            print("\nStopped by user (Ctrl+C).")

        finally:
            poller.restore()
            pressure_bridge.stop_recording()
            pose_rec.stop()
            force_rec.stop()

            # Automatic preprocessing for EE pose and GSV force
            ee_proc_path, gsv_proc_path = (None, None)
            if not args.no_preprocess:
                ee_proc_path, gsv_proc_path = preprocess_ee_and_force(ee_raw_path, gsv_raw_path)

            total_frames = len(frames_list)
            if total_frames == 0:
                print("No radar frames captured; radar .npz not saved.")
                return

            print(f"\nSaving {total_frames} radar frames to disk...")
            frames_arr = np.stack(frames_list, axis=0)
            frame_indices_arr = np.array(frame_indices, dtype=np.int32)
            ts_utc_arr = np.array(timestamps_utc_s, dtype=np.float64)
            ts_perf_arr = np.array(timestamps_perf_s, dtype=np.float64)

            np.savez_compressed(
                str(npz_path),
                frames=frames_arr,
                frame_indices=frame_indices_arr,
                timestamps_utc_s=ts_utc_arr,
                timestamps_perf_s=ts_perf_arr,
            )

            duration_s = float(ts_perf_arr[-1] - ts_perf_arr[0]) if total_frames > 1 else 0.0
            mean_fps = (total_frames - 1) / duration_s if duration_s > 0 else args.frate

            metadata = {
                "trial_tag": args.tag,
                "notes": args.notes,
                "recording_start_utc_iso": start_dt.isoformat(),
                "recording_start_utc_s": t0_utc,
                "npz_file": npz_path.name,
                "total_frames": total_frames,
                "duration_s": round(duration_s, 4),
                "mean_fps_hz": round(mean_fps, 3),
                "frames_shape": list(frames_arr.shape),
                "frames_axes": ["frame", "rx_antenna", "chirp", "sample"],
                "setup_geometry": {
                    "mount_type": "ceiling_top_down",
                    "ceiling_to_floor_m": args.ceiling_height,
                    "fall_side": "left_side_of_bed_forward_from_sitting",
                },
                "sensor": {
                    "sdk_version": sdk_version,
                    "sensor_type": sensor_type,
                    "board_uuid": board_uuid,
                    "num_rx_antennas": num_rx_antennas,
                },
                "radar_config": {
                    "frame_rate_hz": args.frate,
                    "frame_repetition_time_s": 1.0 / args.frate,
                    "num_chirps_per_frame": num_chirps,
                    "num_samples_per_chirp": num_samples,
                    "chirp_repetition_time_s": prt_s,
                    "start_frequency_Hz": float(chirp.start_frequency_Hz),
                    "end_frequency_Hz": float(chirp.end_frequency_Hz),
                    "bandwidth_Hz": bandwidth_hz,
                    "center_frequency_Hz": (float(chirp.start_frequency_Hz) + float(chirp.end_frequency_Hz)) / 2.0,
                    "sample_rate_Hz": float(chirp.sample_rate_Hz),
                    "rx_mask": int(chirp.rx_mask),
                    "tx_mask": int(chirp.tx_mask),
                    "tx_power_level": int(chirp.tx_power_level),
                    "if_gain_dB": int(chirp.if_gain_dB),
                    "lp_cutoff_Hz": int(chirp.lp_cutoff_Hz),
                    "hp_cutoff_Hz": int(chirp.hp_cutoff_Hz),
                },
                "actual_metrics": {
                    "max_range_m": float(actual_metrics.max_range_m),
                    "range_resolution_m": float(actual_metrics.range_resolution_m),
                    "max_speed_m_s": float(actual_metrics.max_speed_m_s),
                    "speed_resolution_m_s": float(actual_metrics.speed_resolution_m_s),
                    "center_frequency_Hz": float(actual_metrics.center_frequency_Hz),
                },
                "sequence_dump": seq_dict,
                "events": events,
                "pressure_recording": {
                    "frame_csv": pressure_bridge.frame_path,
                    "imu_csv": pressure_bridge.imu_path,
                    "started_utc_s": pressure_bridge.start_utc_s,
                    "started_radar_elapsed_s": pressure_bridge.start_elapsed_s,
                } if pressure_bridge.frame_path else None,
                "ee_pose_recording": {
                    "raw_csv": str(ee_raw_path) if ee_raw_path.exists() else None,
                    "processed_csv": str(ee_proc_path) if ee_proc_path else None,
                    "rows": pose_rec.row_count,
                    "started_utc_s": pose_rec.start_utc_s,
                    "started_radar_elapsed_s": pose_rec.start_elapsed_s,
                } if ee_raw_path.exists() else None,
                "gsv_force_recording": {
                    "raw_csv": str(gsv_raw_path) if gsv_raw_path.exists() else None,
                    "processed_csv": str(gsv_proc_path) if gsv_proc_path else None,
                    "rows": force_rec.row_count,
                    "port": args.gsv_port,
                    "baudrate": args.gsv_baudrate,
                    "started_utc_s": force_rec.start_utc_s,
                    "started_radar_elapsed_s": force_rec.start_elapsed_s,
                } if gsv_raw_path.exists() else None,
            }

            with json_path.open("w", encoding="utf-8") as f:
                json.dump(metadata, f, indent=2)

            print("=" * 72)
            print(f"Saved Radar Cube : {npz_path} ({npz_path.stat().st_size / (1024*1024):.2f} MB)")
            print(f"Saved Metadata   : {json_path}")
            if pressure_bridge.frame_path:
                print(f"Saved Press. Mat : {pressure_bridge.frame_path}")
                print(f"Saved Press. IMU : {pressure_bridge.imu_path}")
            if ee_raw_path.exists():
                print(f"Saved EE Pose    : {ee_raw_path} ({pose_rec.row_count} rows)")
            if ee_proc_path:
                print(f"Saved EE Proc.   : {ee_proc_path}")
            if gsv_raw_path.exists():
                print(f"Saved GSV Force  : {gsv_raw_path} ({force_rec.row_count} rows)")
            if gsv_proc_path:
                print(f"Saved GSV Proc.  : {gsv_proc_path}")
            print(f"Duration / Rate  : {duration_s:.2f} s @ {mean_fps:.2f} Hz ({len(events)} event markers)")
            print("=" * 72)

            verify_recorded_data(
                npz_path=npz_path,
                total_frames=total_frames,
                check_pressure=not args.no_pressure,
                pressure_frame_path=pressure_bridge.frame_path,
                pressure_imu_path=pressure_bridge.imu_path,
                check_pose=not args.no_pose,
                ee_raw_path=ee_raw_path,
                ee_proc_path=ee_proc_path,
                check_force=not args.no_force,
                gsv_raw_path=gsv_raw_path,
                gsv_proc_path=gsv_proc_path,
                check_preprocess=not args.no_preprocess,
            )


if __name__ == "__main__":
    main()

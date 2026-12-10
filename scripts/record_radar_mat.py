# ===========================================================================
# Radar + Pressure Mat Synchronized Recorder for Ceiling-Mounted Bed Fall Detection
# Target Radar  : Infineon BGT60TR13C (60 GHz FMCW, 1 TX, 3 RX antennas)
# Target Mat    : BedGuard 20-Pixel Pressure Mat + Dual Bed IMUs
# ===========================================================================

import argparse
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
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

PRESSURE_SRC_DIR = PROJECT_ROOT / "pressure_sensor" / "PlottingScriptTUM" / "src"
PRESSURE_REC_DIR = PROJECT_ROOT / "recordings" / "mat_recordings"

try:
    import msvcrt
    HAS_MSVCRT = True
except ImportError:
    HAS_MSVCRT = False
    import termios
    import tty

from ifxradarsdk import get_version_full
from ifxradarsdk.fmcw import DeviceFmcw
from ifxradarsdk.fmcw.types import (
    FmcwSimpleSequenceConfig,
    FmcwMetrics,
    create_dict_from_sequence,
)


KEY_LABELS = {
    " ": "SYNC_TAP",
    "s": "SYNC_TAP",
    "p": "PUSH_START",
    "f": "FALLING",
    "l": "LANDED_FLOOR",
    "b": "ON_BED_STATIC",
    "r": "RESET",
}


class TerminalKeyPoller:
    """Non-blocking single-key reader that works on both Linux/macOS (termios) and Windows (msvcrt)."""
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
        else:
            if self.old_settings is not None:
                rlist, _, _ = select.select([sys.stdin], [], [], 0)
                if rlist:
                    ch = sys.stdin.read(1)
                    return ch.lower()
            return None

    def restore(self):
        if self.old_settings is not None:
            try:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
            except Exception:
                pass
            self.old_settings = None


class PressureMatSyncBridge:
    """
    Synchronizes Pressure Mat recording with Radar recording & PUSH_START:
      1. If oob_plotter.py GUI is running (UDP 127.0.0.1:50555), triggers its BedRecorder
         remotely and receives keypress events ('1'/'f' -> PUSH_START, '2'/'l' -> LANDED_FLOOR).
      2. Otherwise, if a non-Infineon USB serial port is present and --direct-pressure is used,
         starts the BedGuard serial reader thread directly in this process.
    """
    def __init__(self, enabled=True, rec_dir=None):
        self.enabled = enabled
        self.rec_dir = str(rec_dir or PRESSURE_REC_DIR)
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
            # Wait up to 150 ms for GUI reply (works on UDP sockets across Windows & Linux)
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
        """If oob_plotter GUI is not running, check if a BedGuard serial port is available."""
        if not self.enabled:
            return
        reply = self._send_plotter_cmd("PING")
        if reply.get("ok"):
            print(f"[Pressure Sync] Connected to live oob_plotter.py GUI (recording={self.is_recording})")
            return

        if str(PRESSURE_SRC_DIR) not in sys.path:
            sys.path.insert(0, str(PRESSURE_SRC_DIR))
        try:
            from oob_serial_base import list_ports
            non_radar_ports = [
                p.device for p in list_ports.comports()
                if getattr(p, "vid", None) not in (None, 0x058B)
                and "ifx" not in (p.description or "").lower()
                and "infineon" not in (getattr(p, "manufacturer", "") or "").lower()
            ]
            if non_radar_ports:
                import oob_serial_handler_simple as bsh
                self.bsh = bsh
                self.bsh.current_serial_port = non_radar_ports[0]
                self.bsh.stop_serial_event.clear()
                self.direct_thread = threading.Thread(target=self.bsh.serial_reader, daemon=True)
                self.direct_thread.start()
                print(f"[Pressure Sync] Direct USB connection opened on {non_radar_ports[0]}")
        except Exception:
            pass

    def start_recording(self, elapsed_s: float, event_label: str = ""):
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
        """Stamp an event label (e.g. PUSH_START, LANDED_FLOOR, SYNC_TAP) into the active pressure mat CSV."""
        if not self.enabled or not self.is_recording:
            return
        if self.bsh is not None and self.bsh.recorder.is_recording:
            self.bsh.recorder.mark_event(label)
        else:
            self._send_plotter_cmd("MARK", event_label=label)

    def poll_remote_event(self):
        """Check if user pressed '1'/'f' (PUSH_START) or '2'/'l' (LANDED_FLOOR) inside oob_plotter GUI."""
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
        except (BlockingIOError, OSError, Exception):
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


def parse_args():
    parser = argparse.ArgumentParser(
        description="Record raw 60GHz FMCW radar cubes + synchronized pressure mat & timestamps."
    )
    parser.add_argument(
        "-t", "--tag", type=str, default="trial",
        help="Trial name/tag (e.g. 'fall_left_01', 'static_bed_01', 'walk_by_01')"
    )
    parser.add_argument(
        "-o", "--outdir", type=str, default=None,
        help="Per-trial directory (default: recordings/Trial<N>_<YYYYMMDD_HHMMSS> with radar/, mat/, dummy/ subfolders)"
    )
    parser.add_argument(
        "-d", "--duration", type=float, default=10.0,
        help="Auto-stop recording duration in seconds (default: 10.0; 0 = run until 'q' or Ctrl+C)"
    )
    parser.add_argument(
        "-n", "--nframes", type=int, default=0,
        help="Number of frames to record (default 0 = unlimited)"
    )
    parser.add_argument(
        "-f", "--frate", type=float, default=20.0,
        help="Frame rate in Hz (default: 20.0 Hz for capturing fast fall dynamics)"
    )
    parser.add_argument(
        "--max-range", type=float, default=3.84,
        help="Max range in meters (default: 3.84m, covers 2.5m ceiling-to-floor + slant range)"
    )
    parser.add_argument(
        "--range-res", type=float, default=0.06,
        help="Range resolution in meters (default: 0.06m -> 128 samples/chirp, 2.5 GHz bandwidth)"
    )
    parser.add_argument(
        "--max-speed", type=float, default=4.0,
        help="Max unambiguous radial speed in m/s (default: 4.0 m/s for free-fall off bed)"
    )
    parser.add_argument(
        "--speed-res", type=float, default=0.125,
        help="Speed resolution in m/s (default: 0.125 m/s -> 64 chirps/frame)"
    )
    parser.add_argument(
        "--ceiling-height", type=float, default=2.5,
        help="Sensor mounting height above floor in meters (default: 2.5m)"
    )
    parser.add_argument(
        "--start-pressure-on-init", dest="start_pressure_on_init", action="store_true", default=True,
        help="Start pressure mat recording immediately at radar startup (default: enabled)"
    )
    parser.add_argument(
        "--wait-pressure-for-push", dest="start_pressure_on_init", action="store_false",
        help="Wait to start pressure mat recording until 'p' PUSH_START or 'm' is pressed"
    )
    parser.add_argument(
        "--no-pressure-sync", action="store_true",
        help="Disable automatic pressure sensor mat start/stop synchronization"
    )
    parser.add_argument(
        "--notes", type=str, default="",
        help="Optional notes about this trial (e.g. 'dummy sitting left edge, pushed forward')"
    )
    return parser.parse_args()


def _check_csv_file(path):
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


def verify_recorded_data(npz_path, total_frames, check_pressure, pressure_frame_path, pressure_imu_path):
    """Print a post-recording integrity check verifying no file is missing, empty, or header-only."""
    checks = []
    p_npz = Path(npz_path)
    if p_npz.exists() and p_npz.stat().st_size > 0 and total_frames > 0:
        checks.append((
            "Radar (.npz)",
            True,
            f"{total_frames} frames ({p_npz.stat().st_size / (1024 * 1024):.2f} MB) — {p_npz.name}",
        ))
    else:
        checks.append(("Radar (.npz)", False, f"EMPTY/MISSING ({total_frames} frames)"))

    if check_pressure:
        ok, msg = _check_csv_file(pressure_frame_path)
        checks.append(("Pressure Mat", ok, msg))
        ok_imu, msg_imu = _check_csv_file(pressure_imu_path)
        checks.append(("Pressure IMU", ok_imu, msg_imu))

    all_ok = all(ok for _, ok, _ in checks)
    print("\n" + "=" * 68)
    print("POST-RECORDING DATA CHECK")
    print("-" * 68)
    for label, ok, msg in checks:
        status = "OK  " if ok else "FAIL"
        print(f"  [{status}] {label:<15}: {msg}")
    print("-" * 68)
    if all_ok:
        print("  RESULT: ALL ENABLED SENSORS RECORDED VALID DATA.")
    else:
        failed = [label for label, ok, _ in checks if not ok]
        print(f"  WARNING: CHECK FAILED FOR -> {', '.join(failed)}")
        print("  (One or more files are missing, empty, or contain only a header row!)")
    print("=" * 68)
    return all_ok


def main():
    args = parse_args()
    start_dt = datetime.datetime.now(datetime.timezone.utc)
    local_ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    timestamp_str = local_ts
    base_name = f"{timestamp_str}_{args.tag}"

    if args.outdir is not None:
        outdir_path = Path(args.outdir)
        if not outdir_path.is_absolute():
            outdir_path = PROJECT_ROOT / outdir_path
        radar_dir = outdir_path
        mat_dir = PRESSURE_REC_DIR
    else:
        recordings_root = PROJECT_ROOT / "recordings"
        existing_nums = []
        if recordings_root.is_dir():
            for d in recordings_root.iterdir():
                if d.is_dir():
                    m = re.match(r"^Trial(\d+)_", d.name, re.IGNORECASE)
                    if m:
                        existing_nums.append(int(m.group(1)))
        trial_num = max(existing_nums, default=0) + 1
        trial_dir = recordings_root / f"Trial{trial_num}_{local_ts}"
        radar_dir = trial_dir / "radar"
        mat_dir = trial_dir / "mat"
        dummy_dir = trial_dir / "dummy"
        dummy_dir.mkdir(parents=True, exist_ok=True)
        (dummy_dir / ".gitkeep").touch()

    radar_dir.mkdir(parents=True, exist_ok=True)
    mat_dir.mkdir(parents=True, exist_ok=True)

    npz_path = str(radar_dir / f"{base_name}.npz")
    json_path = str(radar_dir / f"{base_name}_meta.json")

    pressure_bridge = PressureMatSyncBridge(enabled=not args.no_pressure_sync, rec_dir=mat_dir)
    pressure_bridge.start_direct_serial_if_needed()

    with DeviceFmcw() as device:
        sdk_version = get_version_full()
        sensor_type = str(device.get_sensor_type())
        board_uuid = device.get_board_uuid()
        sensor_info = device.get_sensor_information()
        num_rx_antennas = sensor_info["num_rx_antennas"]

        print("=" * 68)
        print(f"Radar SDK Version : {sdk_version}")
        print(f"Sensor            : {sensor_type} (UUID: {board_uuid})")
        print(f"RX Antennas       : {num_rx_antennas}")
        print(f"Ceiling Height    : {args.ceiling_height:.2f} m (top-down mount)")
        print("=" * 68)

        # Configure radar via physical metrics tailored for ceiling-mounted fall detection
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
        chirp.sample_rate_Hz = 2_000_000  # 2 MHz ADC -> 64 us active sampling for 128 samples
        chirp.rx_mask = (1 << num_rx_antennas) - 1  # Enable all 3 RX antennas (mask = 7)
        chirp.tx_mask = 1
        chirp.tx_power_level = 31
        chirp.if_gain_dB = 33
        chirp.lp_cutoff_Hz = 500000
        chirp.hp_cutoff_Hz = 80000

        device.set_acquisition_sequence(sequence)

        # Read back actual realized metrics from hardware sequence
        actual_metrics = device.metrics_from_sequence(chirp_loop)
        seq_dict = create_dict_from_sequence(sequence)

        num_chirps = int(chirp_loop.loop.num_repetitions)
        num_samples = int(chirp.num_samples)
        prt_s = float(chirp_loop.loop.repetition_time_s)
        bandwidth_hz = abs(float(chirp.end_frequency_Hz) - float(chirp.start_frequency_Hz))

        print(f"Configured Frame Shape : ({num_rx_antennas} RX, {num_chirps} chirps, {num_samples} samples)")
        print(f"Frame Rate             : {args.frate:.1f} Hz (period: {1000.0 / args.frate:.1f} ms)")
        print(f"Chirp Bandwidth        : {bandwidth_hz / 1e9:.3f} GHz ({chirp.start_frequency_Hz / 1e9:.3f} -> {chirp.end_frequency_Hz / 1e9:.3f} GHz)")
        print(f"Chirp Repetition (PRT) : {prt_s * 1e6:.1f} us")
        print(f"Actual Max Range       : {actual_metrics.max_range_m:.2f} m (resolution: {actual_metrics.range_resolution_m * 100:.1f} cm)")
        print(f"Actual Max Speed       : +/-{actual_metrics.max_speed_m_s:.2f} m/s (resolution: {actual_metrics.speed_resolution_m_s:.3f} m/s)")
        print("-" * 68)
        print("LIVE EVENT KEYS (press in terminal OR in oob_plotter GUI):")
        print("  [p]            : Mark PUSH_START in both Radar & Pressure Mat (or start Mat if idle)")
        print("  [m]            : Start Pressure Mat recording early (pre-push baseline)")
        print("  [l]            : Mark LANDED_FLOOR (dummy hits floor)")
        print("  [SPACE] or [s] : Mark SYNC_TAP (tap bed/dummy to sync with pressure mat & IMU)")
        print("  [b]            : Mark ON_BED_STATIC")
        print("  [r]            : Mark RESET")
        print("  [q] or Ctrl+C  : Stop BOTH Radar and Pressure Mat recording and save files")
        print("-" * 68)

        frames_list = []
        frame_indices = []
        timestamps_utc_s = []
        timestamps_perf_s = []
        events = []

        t0_utc = time.time()
        t0_perf = time.perf_counter()
        frame_idx = 0

        if args.start_pressure_on_init:
            if pressure_bridge.start_recording(0.0):
                print(f">>> [PRESSURE MAT] Started recording -> {pressure_bridge.frame_path}")

        poller = TerminalKeyPoller()

        try:
            while True:
                if args.duration > 0 and (time.perf_counter() - t0_perf) >= args.duration:
                    print(f"\nReached recording duration ({args.duration:.1f}s) -> stopping recording...")
                    break
                if args.nframes > 0 and frame_idx >= args.nframes:
                    print(f"\nReached requested frame count ({args.nframes}).")
                    break

                # Poll for instant keypress markers (from terminal OR from oob_plotter GUI)
                key = poller.poll() or pressure_bridge.poll_remote_event()
                if key is not None:
                    if key == "q":
                        print("\n'q' pressed -> stopping recording...")
                        break
                    elif key == "m":
                        ev_perf = time.perf_counter() - t0_perf
                        if pressure_bridge.start_recording(ev_perf):
                            print(f"\n>>> [PRESSURE MAT] Started recording at t={ev_perf:7.3f}s -> {pressure_bridge.frame_path}")
                    elif key in KEY_LABELS:
                        ev_utc = time.time()
                        ev_perf = time.perf_counter() - t0_perf
                        label = KEY_LABELS[key]

                        # Pressing 'p' (PUSH_START) simultaneously starts the pressure sensor mat recording!
                        if key == "p" and not pressure_bridge.is_recording:
                            if pressure_bridge.start_recording(ev_perf, event_label=label):
                                print(
                                    f"\n>>> [PRESSURE MAT] Auto-started with PUSH_START at t={ev_perf:7.3f}s "
                                    f"-> {pressure_bridge.frame_path}"
                                )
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

                # Fetch next radar frame cube: shape (num_rx, num_chirps, num_samples)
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
                    p_tag = "REC" if pressure_bridge.is_recording else "idle"
                    sys.stdout.write(
                        f"\rRecording frame {frame_idx:<5} | elapsed: {t_perf:6.1f}s | "
                        f"rate: {fps_est:4.1f} Hz | events: {len(events)} | mat: {p_tag}"
                    )
                    sys.stdout.flush()

                frame_idx += 1

        except KeyboardInterrupt:
            print("\nStopped by user (Ctrl+C).")

        finally:
            poller.restore()
            pressure_bridge.stop_recording()
            total_frames = len(frames_list)
            if total_frames == 0:
                print("No frames captured; nothing saved.")
                return

            print(f"\nSaving {total_frames} frames to disk...")
            frames_arr = np.stack(frames_list, axis=0)  # (N_frames, num_rx, num_chirps, num_samples)
            frame_indices_arr = np.array(frame_indices, dtype=np.int32)
            ts_utc_arr = np.array(timestamps_utc_s, dtype=np.float64)
            ts_perf_arr = np.array(timestamps_perf_s, dtype=np.float64)

            np.savez_compressed(
                npz_path,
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
                "npz_file": os.path.basename(npz_path),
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
            }

            with open(json_path, "w", encoding="utf-8") as f:
                json.dump(metadata, f, indent=2)

            print("=" * 68)
            print(f"Saved Radar Cube : {npz_path} ({os.path.getsize(npz_path) / (1024*1024):.2f} MB)")
            print(f"Saved Metadata   : {json_path}")
            if pressure_bridge.frame_path:
                print(f"Saved Press. Mat : {pressure_bridge.frame_path}")
                print(f"Saved Press. IMU : {pressure_bridge.imu_path}")
            print(f"Cube Shape       : {frames_arr.shape} [frames, rx, chirps, samples]")
            print(f"Effective Rate   : {mean_fps:.2f} Hz over {duration_s:.2f} s ({len(events)} event markers)")
            print("=" * 68)

            verify_recorded_data(
                npz_path=npz_path,
                total_frames=total_frames,
                check_pressure=not args.no_pressure_sync,
                pressure_frame_path=pressure_bridge.frame_path,
                pressure_imu_path=pressure_bridge.imu_path,
            )


if __name__ == "__main__":
    main()

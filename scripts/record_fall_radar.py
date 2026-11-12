# ===========================================================================
# Radar Raw Data Recorder for Ceiling-Mounted Bed Fall Detection
# Target Sensor: Infineon BGT60TR13C (60 GHz FMCW, 1 TX, 3 RX antennas)
# ===========================================================================

import argparse
import datetime
import json
import os
import sys
import time
import numpy as np

try:
    import msvcrt
    HAS_MSVCRT = True
except ImportError:
    HAS_MSVCRT = False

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


def poll_keypress():
    """Non-blocking single keypress reader on Windows (msvcrt)."""
    if not HAS_MSVCRT:
        return None
    if msvcrt.kbhit():
        ch = msvcrt.getwch()
        # Handle special keys (arrows/function keys prefix with \x00 or \xe0)
        if ch in ("\x00", "\xe0"):
            if msvcrt.kbhit():
                msvcrt.getwch()
            return None
        return ch.lower()
    return None


def parse_args():
    parser = argparse.ArgumentParser(
        description="Record raw 60GHz FMCW radar cubes + sync timestamps for bed fall detection."
    )
    parser.add_argument(
        "-t", "--tag", type=str, default="trial",
        help="Trial name/tag (e.g. 'fall_left_01', 'static_bed_01', 'walk_by_01')"
    )
    parser.add_argument(
        "-o", "--outdir", type=str, default="recordings",
        help="Directory to save .npz and _meta.json files (default: recordings)"
    )
    parser.add_argument(
        "-n", "--nframes", type=int, default=0,
        help="Number of frames to record (default 0 = run continuously until 'q' or Ctrl+C)"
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
        "--notes", type=str, default="",
        help="Optional notes about this trial (e.g. 'dummy sitting left edge, pushed forward')"
    )
    return parser.parse_args()


def main():
    args = parse_args()
    os.makedirs(args.outdir, exist_ok=True)

    start_dt = datetime.datetime.now(datetime.timezone.utc)
    timestamp_str = start_dt.strftime("%Y%m%d_%H%M%S")
    base_name = f"{timestamp_str}_{args.tag}"
    npz_path = os.path.join(args.outdir, f"{base_name}.npz")
    json_path = os.path.join(args.outdir, f"{base_name}_meta.json")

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
        print("LIVE EVENT KEYS (press directly in terminal while recording):")
        print("  [SPACE] or [s] : Mark SYNC_TAP (tap bed/dummy to sync with Linux pressure mat & IMU)")
        print("  [p]            : Mark PUSH_START (dummy begins tipping/falling from bed edge)")
        print("  [l]            : Mark LANDED_FLOOR (dummy hits floor)")
        print("  [b]            : Mark ON_BED_STATIC")
        print("  [r]            : Mark RESET")
        print("  [q] or Ctrl+C  : Stop recording and save files")
        print("-" * 68)

        frames_list = []
        frame_indices = []
        timestamps_utc_s = []
        timestamps_perf_s = []
        events = []

        t0_utc = time.time()
        t0_perf = time.perf_counter()
        frame_idx = 0

        try:
            while True:
                if args.nframes > 0 and frame_idx >= args.nframes:
                    print(f"\nReached requested frame count ({args.nframes}).")
                    break

                # Poll for instant keypress markers
                key = poll_keypress()
                if key is not None:
                    if key == "q":
                        print("\n'q' pressed -> stopping recording...")
                        break
                    elif key in KEY_LABELS:
                        ev_utc = time.time()
                        ev_perf = time.perf_counter() - t0_perf
                        label = KEY_LABELS[key]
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
                    sys.stdout.write(
                        f"\rRecording frame {frame_idx:<5} | elapsed: {t_perf:6.1f}s | "
                        f"rate: {fps_est:4.1f} Hz | events: {len(events)}"
                    )
                    sys.stdout.flush()

                frame_idx += 1

        except KeyboardInterrupt:
            print("\nStopped by user (Ctrl+C).")

        finally:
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
            }

            with open(json_path, "w", encoding="utf-8") as f:
                json.dump(metadata, f, indent=2)

            print("=" * 68)
            print(f"Saved Radar Cube : {npz_path} ({os.path.getsize(npz_path) / (1024*1024):.2f} MB)")
            print(f"Saved Metadata   : {json_path}")
            print(f"Cube Shape       : {frames_arr.shape} [frames, rx, chirps, samples]")
            print(f"Effective Rate   : {mean_fps:.2f} Hz over {duration_s:.2f} s ({ len(events) } event markers)")
            print("=" * 68)


if __name__ == "__main__":
    main()


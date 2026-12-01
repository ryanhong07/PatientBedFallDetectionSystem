# ===========================================================================
# Loader & feature extractor for BedGuard / TUM 20-pixel pressure mat + dual
# bed IMUs recorded via PressureSensor/PlottingScriptTUM (oob_recording.py).
#
# Each recording consists of two CSV files:
#   - bed_recording_<YYYY-MM-DD_HH-MM-SS>.csv      (~10 Hz frame stream)
#   - bed_recording_<YYYY-MM-DD_HH-MM-SS>_imu.csv  (12.5 Hz per IMU, ImuClock)
# ===========================================================================

import csv
import datetime
import os
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

TIMESTAMP_FORMAT = "%Y-%m-%d %H:%M:%S.%f"
NUM_SENSORS = 20
BASELINE_OFFSET = 10.0


def _parse_ts(ts_str: str) -> float:
    return datetime.datetime.strptime(ts_str.strip(), TIMESTAMP_FORMAT).timestamp()


@dataclass
class PressureData:
    time_s: np.ndarray              # (n_frames,) de-jittered elapsed time [s] from t0_utc
    raw_timestamps_s: np.ndarray    # (n_frames,) raw host arrival elapsed time [s]
    t0_utc_s: float                 # UTC epoch timestamp corresponding to time_s == 0
    dt_s: float                     # fitted frame period [s] (~0.107 s -> ~9.35 Hz)
    bed_state: np.ndarray           # (n_frames,) int: 0=empty, 1=sitting, 2=lying
    raw: np.ndarray                 # (n_frames, 20) raw counts
    calibrated: np.ndarray          # (n_frames, 20) calibrated = raw - baseline - drift - 10
    baseline: np.ndarray            # (n_frames, 20) baseline (incl. IMU offset)
    drift: np.ndarray               # (n_frames, 20) drift model
    active_load: np.ndarray         # (n_frames, 20) max(0, calibrated + 10) = net load above baseline+drift
    imu_angles_deg: np.ndarray      # (n_frames, 4) [IMU1_Roll, IMU1_Pitch, IMU2_Roll, IMU2_Pitch]
    total_raw: np.ndarray           # (n_frames,) sum of raw across all 20 sensors
    total_load: np.ndarray          # (n_frames,) sum of active_load across all 20 sensors
    unloading_rate: np.ndarray      # (n_frames,) max(0, -d(total_raw)/dt) [counts/s]
    cop_zone: np.ndarray            # (n_frames,) longitudinal Center of Pressure in [0..3]
    cop_lateral: np.ndarray         # (n_frames,) lateral Center of Pressure in [0..4]
    imu1_time_s: np.ndarray         # (n_imu1,) elapsed time [s] relative to t0_utc
    imu1_accel: np.ndarray          # (n_imu1, 3) [m/s^2]
    imu1_gyro: np.ndarray           # (n_imu1, 3) [rad/s]
    imu2_time_s: np.ndarray         # (n_imu2,) elapsed time [s] relative to t0_utc
    imu2_accel: np.ndarray          # (n_imu2, 3) [m/s^2]
    imu2_gyro: np.ndarray           # (n_imu2, 3) [rad/s]
    activity: np.ndarray            # (n_frames,) combined unloading + bed IMU recoil activity
    events: dict = field(default_factory=dict)
    meta: dict = field(default_factory=dict)

    @property
    def fs_hz(self) -> float:
        return 1.0 / self.dt_s


def load_pressure_recording(frame_csv_path: str, imu_csv_path: Optional[str] = None) -> PressureData:
    """
    Load a pressure mat CSV recording and its companion *_imu.csv file.
    Reconstructs the true uniform ~10 Hz frame grid using lower-envelope de-jittering
    (matching ImuClock in oob_recording.py) to remove USB serial batch arrival jitter.
    """
    if frame_csv_path.endswith("_imu.csv"):
        imu_csv_path = frame_csv_path
        frame_csv_path = frame_csv_path[:-8] + ".csv"
    if imu_csv_path is None:
        candidate = os.path.splitext(frame_csv_path)[0] + "_imu.csv"
        if os.path.exists(candidate):
            imu_csv_path = candidate

    with open(frame_csv_path, "r", encoding="utf-8") as f:
        rows = list(csv.reader(f))
    if len(rows) < 2:
        raise ValueError(f"Pressure CSV '{frame_csv_path}' contains no data rows.")

    header, data_rows = rows[0], rows[1:]
    n_frames = len(data_rows)

    ts_utc = np.array([_parse_ts(r[0]) for r in data_rows], dtype=np.float64)
    bed_state = np.array([int(float(r[1])) for r in data_rows], dtype=np.int32)

    raw = np.zeros((n_frames, NUM_SENSORS), dtype=np.float64)
    calibrated = np.zeros((n_frames, NUM_SENSORS), dtype=np.float64)
    baseline = np.zeros((n_frames, NUM_SENSORS), dtype=np.float64)
    drift = np.zeros((n_frames, NUM_SENSORS), dtype=np.float64)

    for s in range(NUM_SENSORS):
        base_col = 2 + 4 * s
        raw[:, s] = [float(r[base_col]) for r in data_rows]
        calibrated[:, s] = [float(r[base_col + 1]) for r in data_rows]
        baseline[:, s] = [float(r[base_col + 2]) for r in data_rows]
        drift[:, s] = [float(r[base_col + 3]) for r in data_rows]

    angle_col = 2 + 4 * NUM_SENSORS
    imu_angles_deg = np.array(
        [[float(r[angle_col + k]) for k in range(4)] for r in data_rows],
        dtype=np.float64,
    )
    event_col = angle_col + 4
    marked_events = []
    for f_idx, r in enumerate(data_rows):
        if len(r) > event_col and r[event_col].strip():
            for lbl in r[event_col].strip().split(";"):
                if lbl:
                    marked_events.append({"frame_idx": f_idx, "label": lbl})

    # De-jitter serial batch arrivals using linear fit across batch-end frames
    idx = np.arange(n_frames, dtype=np.float64)
    batch_ends = np.where(np.diff(ts_utc) > 0.08)[0]
    if len(batch_ends) >= 3:
        dt_s, t0_utc_s = np.polyfit(batch_ends, ts_utc[batch_ends], 1)
        dt_s, t0_utc_s = float(dt_s), float(t0_utc_s)
    else:
        dt_s = float((ts_utc[-1] - ts_utc[0]) / max(n_frames - 1, 1))
        t0_utc_s = float(ts_utc[0])
    time_s = idx * dt_s
    raw_timestamps_s = ts_utc - ts_utc[0]

    active_load = np.maximum(0.0, calibrated + BASELINE_OFFSET)
    total_raw = raw.sum(axis=1)
    total_load = active_load.sum(axis=1)
    unloading_rate = np.maximum(0.0, -np.gradient(total_raw, time_s))

    # Spatial Center of Pressure (4 zones x 5 lateral columns)
    zones = np.arange(NUM_SENSORS) // 5
    lats = np.arange(NUM_SENSORS) % 5
    denom = np.maximum(total_load, 1.0)
    cop_zone = (active_load @ zones) / denom
    cop_lateral = (active_load @ lats) / denom

    # Load companion IMU file if present
    imu1_t = np.zeros(0, dtype=np.float64)
    imu1_acc = np.zeros((0, 3), dtype=np.float64)
    imu1_gyr = np.zeros((0, 3), dtype=np.float64)
    imu2_t = np.zeros(0, dtype=np.float64)
    imu2_acc = np.zeros((0, 3), dtype=np.float64)
    imu2_gyr = np.zeros((0, 3), dtype=np.float64)

    imu_act_on_frames = np.zeros(n_frames, dtype=np.float64)

    if imu_csv_path and os.path.exists(imu_csv_path):
        with open(imu_csv_path, "r", encoding="utf-8") as f:
            imu_rows = list(csv.reader(f))[1:]
        for imu_id in (1, 2):
            sub = [r for r in imu_rows if int(r[1]) == imu_id]
            if not sub:
                continue
            t_i = np.array([_parse_ts(r[0]) - t0_utc_s for r in sub], dtype=np.float64)
            acc = np.array([[float(r[2]), float(r[3]), float(r[4])] for r in sub], dtype=np.float64)
            gyr = np.array([[float(r[5]), float(r[6]), float(r[7])] for r in sub], dtype=np.float64)
            n_rest = max(5, min(25, len(acc) // 3))
            acc_dev = np.linalg.norm(acc - np.median(acc[:n_rest], axis=0), axis=1)
            gyr_dev = np.linalg.norm(gyr - np.median(gyr[:n_rest], axis=0), axis=1)
            imu_act_on_frames += np.interp(time_s, t_i, acc_dev + 5.0 * gyr_dev)
            if imu_id == 1:
                imu1_t, imu1_acc, imu1_gyr = t_i, acc, gyr
            else:
                imu2_t, imu2_acc, imu2_gyr = t_i, acc, gyr

    # Combined activity curve (mattress unloading rate + bed IMU recoil)
    activity = unloading_rate + 25.0 * imu_act_on_frames

    # Detect key biomechanical events in pressure mat time
    events = {}
    initial_load = float(np.median(total_load[:max(5, n_frames // 4)]))
    final_load = float(np.median(total_load[-max(5, n_frames // 5):]))
    if initial_load - final_load > 50.0:
        # Unloading onset: last frame where load >= 95% of initial load before peak drop
        peak_drop_idx = int(np.argmax(unloading_rate))
        pre_frames = np.where(total_load[:peak_drop_idx + 1] >= 0.95 * initial_load)[0]
        onset_idx = int(pre_frames[-1]) if len(pre_frames) else max(0, peak_drop_idx - 2)
        # 50% unloading point
        mid_thresh = 0.5 * (initial_load + final_load)
        mid_Cross = np.where(total_load <= mid_thresh)[0]
        mid_idx = int(mid_Cross[0]) if len(mid_Cross) else peak_drop_idx
        # Complete bed exit: first frame where net active load drops below 5% of initial load (or < 10 counts)
        exit_thresh = max(5.0, 0.03 * initial_load)
        exit_Cross = np.where(total_load[onset_idx:] <= exit_thresh)[0]
        exit_idx = int(onset_idx + exit_Cross[0]) if len(exit_Cross) else n_frames - 1

        events = {
            "has_fall_unloading": True,
            "initial_load_counts": round(initial_load, 2),
            "final_load_counts": round(final_load, 2),
            "unloading_onset_s": round(float(time_s[onset_idx]), 3),
            "peak_unloading_s": round(float(time_s[peak_drop_idx]), 3),
            "peak_unloading_rate_counts_per_s": round(float(unloading_rate[peak_drop_idx]), 2),
            "half_unloaded_s": round(float(time_s[mid_idx]), 3),
            "bed_exit_complete_s": round(float(time_s[exit_idx]), 3),
            "unloading_duration_s": round(float(time_s[exit_idx] - time_s[onset_idx]), 3),
        }
    else:
        events = {
            "has_fall_unloading": False,
            "initial_load_counts": round(initial_load, 2),
            "final_load_counts": round(final_load, 2),
        }

    for m in marked_events:
        m["elapsed_s"] = round(float(time_s[m["frame_idx"]]), 3)
    events["marked_events"] = marked_events

    return PressureData(
        time_s=time_s,
        raw_timestamps_s=raw_timestamps_s,
        t0_utc_s=t0_utc_s,
        dt_s=float(dt_s),
        bed_state=bed_state,
        raw=raw,
        calibrated=calibrated,
        baseline=baseline,
        drift=drift,
        active_load=active_load,
        imu_angles_deg=imu_angles_deg,
        total_raw=total_raw,
        total_load=total_load,
        unloading_rate=unloading_rate,
        cop_zone=cop_zone,
        cop_lateral=cop_lateral,
        imu1_time_s=imu1_t,
        imu1_accel=imu1_acc,
        imu1_gyro=imu1_gyr,
        imu2_time_s=imu2_t,
        imu2_accel=imu2_acc,
        imu2_gyro=imu2_gyr,
        activity=activity,
        events=events,
        meta={
            "frame_csv": os.path.basename(frame_csv_path),
            "imu_csv": os.path.basename(imu_csv_path) if imu_csv_path else None,
        },
    )

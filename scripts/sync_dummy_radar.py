# ===========================================================================
# Multi-Modal Synchronizer for Bed-Fall Trials:
#   1. Ceiling 60 GHz FMCW Radar (record_fall_radar.py -> .npz + _meta.json)
#   2. MESSRING CrashSoft Dummy Accelerometers/Loads (ISO-MME / CSV / XLS)
#   3. BedGuard 20-Pixel Pressure Mat + Dual Bed IMUs (bed_recording_*.csv)
#
# Time bases:
#   radar    : t_radar    = timestamps_perf_s (0 = start of radar recording)
#   dummy    : t_dummy    = CrashSoft time    (0 = M=BUS trigger T0)
#   pressure : t_pressure = de-jittered 10 Hz mat time (0 = start of mat rec)
#
# Goal:
#   Find offsets so all sensors share the unified radar time axis:
#     t_radar = t_dummy    + offset_s
#     t_radar = t_pressure + pressure_offset_s
# ===========================================================================

import argparse
import glob
import json
import os
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

# Add project root to sys.path so 'helpers' package can always be found
PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from helpers.crashsoft_loader import load_crashsoft, group_triaxial, convert_excel_to_csv
from helpers.pressure_loader import load_pressure_recording


# ---------------------------------------------------------------------------
# Radar side
# ---------------------------------------------------------------------------
def load_radar(npz_path):
    data = np.load(npz_path)
    meta_path = os.path.splitext(npz_path)[0] + "_meta.json"
    meta = {}
    if os.path.exists(meta_path):
        with open(meta_path, "r", encoding="utf-8") as f:
            meta = json.load(f)
    return data, meta


def radar_motion_energy(frames, range_res_m=None, rmin_m=0.0, rmax_m=None):
    """
    frames: (n_frames, n_rx, n_chirps, n_samples)
    Per frame: range FFT -> remove static clutter (mean over chirps) -> sum of energy.
    Returns (n_frames,) motion energy.
    """
    n_frames, n_rx, n_chirps, n_samples = frames.shape
    win = np.hanning(n_samples).astype(np.float32)
    n_bins = n_samples // 2
    b0, b1 = 0, n_bins
    if range_res_m:
        b0 = max(0, int(rmin_m / range_res_m))
        if rmax_m:
            b1 = min(n_bins, int(np.ceil(rmax_m / range_res_m)) + 1)
    energy = np.zeros(n_frames)
    for i in range(n_frames):
        x = frames[i].astype(np.float32)
        x = x - x.mean(axis=-1, keepdims=True)          # remove DC per chirp
        rp = np.fft.rfft(x * win, axis=-1)[..., b0:b1]  # (rx, chirps, bins)
        rp = rp - rp.mean(axis=1, keepdims=True)        # MTI: remove static targets
        energy[i] = np.sum(np.abs(rp) ** 2)
    return energy


# ---------------------------------------------------------------------------
# Dummy side
# ---------------------------------------------------------------------------
def dummy_activity(dummy, window_s, baseline_s=0.3):
    """
    Deviation of all accelerometer channels from their resting value, combined over
    channels, then moving-RMS over 'window_s' (= radar frame period).
    Returns (t, activity) decimated to ~1 kHz.
    """
    t, a = dummy.time_s, dummy.data_g
    fs = dummy.fs_hz
    n_base = max(10, int(baseline_s * fs))
    base = np.median(a[:, :n_base], axis=1, keepdims=True)
    dev2 = np.sum((a - base) ** 2, axis=0)                 # combined squared deviation
    w = max(1, int(round(window_s * fs)))
    c = np.concatenate([[0.0], np.cumsum(dev2)])
    rms = np.sqrt((c[w:] - c[:-w]) / w)                    # trailing window [t-w, t]
    t_rms = t[w - 1:]
    step = max(1, int(fs / 1000))
    return t_rms[::step], rms[::step]


def detect_first_spike(t, act, baseline_s=0.3, k=8.0):
    """First time the activity rises k robust-sigmas above the initial rest level."""
    n_base = max(5, np.searchsorted(t, t[0] + baseline_s))
    med = np.median(act[:n_base])
    mad = np.median(np.abs(act[:n_base] - med)) * 1.4826 + 1e-9
    idx = np.nonzero(act > med + k * mad)[0]
    return float(t[idx[0]]) if len(idx) else None


def zscore_log(x):
    y = np.log1p(x / (np.median(x) + 1e-12))
    return (y - y.mean()) / (y.std() + 1e-12)


def xcorr_offset(t_r, radar_sig, t_d, dummy_sig, lag_min, lag_max, step=0.002, min_overlap=0.5):
    """Search offset (t_radar = t_dummy + lag) maximising Pearson correlation."""
    lags = np.arange(lag_min, lag_max + step, step)
    scores = np.full(len(lags), np.nan)
    rs = zscore_log(radar_sig)
    ds = zscore_log(dummy_sig)
    fps = 1.0 / np.median(np.diff(t_r))
    n_needed = max(8, int(min_overlap * min(len(t_r), (t_d[-1] - t_d[0]) * fps)))
    for i, lag in enumerate(lags):
        td = t_r - lag
        valid = (td >= t_d[0]) & (td <= t_d[-1])
        if valid.sum() < n_needed:
            continue
        a = rs[valid]
        b = np.interp(td[valid], t_d, ds)
        if a.std() < 1e-9 or b.std() < 1e-9:
            continue
        scores[i] = np.corrcoef(a, b)[0, 1]
    if np.all(np.isnan(scores)):
        raise RuntimeError("No overlap between signals in the search range.")
    best = int(np.nanargmax(scores))
    return float(lags[best]), float(scores[best]), lags, scores


def xcorr_pressure_dummy(t_p, p_act, t_d, d_act, lag_min=0.0, lag_max=None, step=0.005):
    """
    Search offset_pd (t_pressure = t_dummy + offset_pd) on the dense dummy time grid.
    """
    if lag_max is None:
        lag_max = float(t_p[-1])
    lags = np.arange(lag_min, lag_max + step, step)
    scores = np.full(len(lags), np.nan)
    ps = zscore_log(p_act)
    ds = zscore_log(d_act)
    for i, lag in enumerate(lags):
        tp_query = t_d + lag
        valid = (tp_query >= t_p[0]) & (tp_query <= t_p[-1])
        if valid.sum() < max(20, int(0.5 * len(t_d))):
            continue
        p_interp = np.interp(tp_query[valid], t_p, ps)
        d_sub = ds[valid]
        if p_interp.std() < 1e-9 or d_sub.std() < 1e-9:
            continue
        scores[i] = np.corrcoef(p_interp, d_sub)[0, 1]
    best = int(np.nanargmax(scores))
    return float(lags[best]), float(scores[best]), lags, scores


# ---------------------------------------------------------------------------
# Resampling dummy & pressure data onto radar frames (for labelling / ML features)
# ---------------------------------------------------------------------------
def per_frame_dummy(dummy, t_frames_dummy, frame_period):
    """For each radar frame window [t-T, t] (in dummy time): mean and peak |a| per channel."""
    t = dummy.time_s
    n_ch, n_fr = dummy.data_g.shape[0], len(t_frames_dummy)
    mean = np.full((n_ch, n_fr), np.nan)
    peak = np.full((n_ch, n_fr), np.nan)
    i0 = np.searchsorted(t, t_frames_dummy - frame_period)
    i1 = np.searchsorted(t, t_frames_dummy, side="right")
    for k in range(n_fr):
        if i1[k] - i0[k] > 0:
            seg = dummy.data_g[:, i0[k]:i1[k]]
            mean[:, k] = seg.mean(axis=1)
            peak[:, k] = np.abs(seg).max(axis=1)
    return mean, peak


def per_frame_pressure(pressure, t_frames_pressure):
    """Interpolate pressure mat features onto the radar frame timestamps."""
    tp = pressure.time_s
    valid = (t_frames_pressure >= tp[0]) & (t_frames_pressure <= tp[-1])
    n_fr = len(t_frames_pressure)

    total_load = np.full(n_fr, np.nan, dtype=np.float32)
    unloading_rate = np.full(n_fr, np.nan, dtype=np.float32)
    cop_zone = np.full(n_fr, np.nan, dtype=np.float32)
    cop_lateral = np.full(n_fr, np.nan, dtype=np.float32)
    active_pixels = np.full((pressure.active_load.shape[1], n_fr), np.nan, dtype=np.float32)

    if np.any(valid):
        tq = t_frames_pressure[valid]
        total_load[valid] = np.interp(tq, tp, pressure.total_load).astype(np.float32)
        unloading_rate[valid] = np.interp(tq, tp, pressure.unloading_rate).astype(np.float32)
        cop_zone[valid] = np.interp(tq, tp, pressure.cop_zone).astype(np.float32)
        cop_lateral[valid] = np.interp(tq, tp, pressure.cop_lateral).astype(np.float32)
        for s in range(pressure.active_load.shape[1]):
            active_pixels[s, valid] = np.interp(tq, tp, pressure.active_load[:, s]).astype(np.float32)

    return total_load, unloading_rate, cop_zone, cop_lateral, active_pixels


def find_default_pressure_csv():
    """Find the latest pressure recording in mat_recordings/ (preferring fall trials)."""
    rec_dir = PROJECT_ROOT / "mat_recordings"
    if not rec_dir.exists():
        return None
    candidates = sorted([
        f for f in glob.glob(os.path.join(str(rec_dir), "bed_recording_*.csv"))
        if not f.endswith("_imu.csv")
    ])
    if not candidates:
        return None
    # Prefer the latest recording that exhibits a fall unloading drop
    for c in reversed(candidates):
        try:
            pdata = load_pressure_recording(c)
            if pdata.events.get("has_fall_unloading"):
                return c
        except Exception:
            pass
    return candidates[-1]


# ---------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(
        description="Synchronize Radar, CrashSoft Dummy, and BedGuard Pressure Mat recordings."
    )
    p.add_argument("--radar", default=None, help="radar .npz (default: latest fall trial in radar_recordings/)")
    p.add_argument("--dummy", default=None, help="ISO-MME test folder / .mme file, or CSV/XLS export (default: latest in dummy_recording/)")
    p.add_argument("--pressure", default=None, help="pressure mat bed_recording_*.csv (default: latest fall trial in mat_recordings/)")
    p.add_argument("--no-pressure", action="store_true", help="skip pressure sensor synchronization")
    p.add_argument("--channels", default=None, help="regex to select dummy channels, e.g. 'HEAD|CHST|PELV'")
    p.add_argument("--unit", default="g", help="CSV only: unit of accel columns (g or m/s^2)")
    p.add_argument("--csv-sep", default=None)
    p.add_argument("--csv-decimal", default=None)
    p.add_argument("--csv-time-scale", type=float, default=1.0, help="CSV only: 1e-3 if time is in ms")
    p.add_argument("--offset", type=float, default=None, help="skip estimation, use this radar-dummy offset [s]")
    p.add_argument("--pressure-offset", type=float, default=None, help="skip estimation, use this radar-pressure offset [s]")
    p.add_argument("--dummy-tap-s", type=float, default=None, help="manual time of sync tap in CrashSoft time [s]")
    p.add_argument("--search-s", type=float, default=1.0, help="+/- search window around coarse offset [s]")
    p.add_argument("--rmin", type=float, default=0.3, help="radar: min range for motion energy [m]")
    p.add_argument("--rmax", type=float, default=None, help="radar: max range for motion energy [m]")
    p.add_argument("-o", "--outdir", default="synced_recordings", help="directory to save *_synced.npz, *_sync.json, and *_sync.png (default: synced_recordings/)")
    p.add_argument("--no-plot", action="store_true", help="skip generating plots")
    p.add_argument("--no-show", action="store_true", help="save plot to file without opening interactive window")
    args = p.parse_args()

    radar_candidates = sorted([
        f for f in glob.glob(os.path.join(str(PROJECT_ROOT / "radar_recordings"), "*.npz"))
        if not f.endswith("_synced.npz")
    ])
    if args.radar:
        radar_path = args.radar
        if not os.path.exists(radar_path):
            if os.path.exists(os.path.join(PROJECT_ROOT, radar_path)):
                radar_path = str(PROJECT_ROOT / radar_path)
            elif os.path.exists(os.path.join(PROJECT_ROOT, "radar_recordings", radar_path)):
                radar_path = str(PROJECT_ROOT / "radar_recordings" / radar_path)
    else:
        if not radar_candidates:
            raise FileNotFoundError("No raw radar trial .npz files found in radar_recordings/")
        radar_path = radar_candidates[-1]

    radar, meta = load_radar(radar_path)
    frames = radar["frames"]
    t_r = radar["timestamps_perf_s"].astype(np.float64)
    fps = meta.get("mean_fps_hz") or 1.0 / np.median(np.diff(t_r))
    frame_T = 1.0 / fps
    rng_res = meta.get("actual_metrics", {}).get("range_resolution_m")
    rmax = args.rmax or meta.get("setup_geometry", {}).get("ceiling_to_floor_m", None)
    events = meta.get("events", [])
    print(f"Radar    : {radar_path}  ({len(t_r)} frames, {fps:.2f} Hz, {t_r[-1]:.2f} s)")

    if args.dummy:
        dummy_path = args.dummy
        if not os.path.exists(dummy_path) and os.path.exists(os.path.join(PROJECT_ROOT, dummy_path)):
            dummy_path = str(PROJECT_ROOT / dummy_path)
        if dummy_path.lower().endswith((".xls", ".xlsx")):
            csv_equiv = os.path.splitext(dummy_path)[0] + ".csv"
            if not os.path.exists(csv_equiv) or os.path.getmtime(csv_equiv) < os.path.getmtime(dummy_path):
                print(f"Converting '{os.path.basename(dummy_path)}' -> '{os.path.basename(csv_equiv)}'...")
                convert_excel_to_csv(dummy_path, csv_equiv)
            dummy_path = csv_equiv
    else:
        dummy_dir = str(PROJECT_ROOT / "dummy_recording")
        for xls_f in sorted(glob.glob(os.path.join(dummy_dir, "*.xls*"))):
            if xls_f.lower().endswith((".xls", ".xlsx")):
                csv_equiv = os.path.splitext(xls_f)[0] + ".csv"
                if not os.path.exists(csv_equiv) or os.path.getmtime(csv_equiv) < os.path.getmtime(xls_f):
                    print(f"Converting '{os.path.basename(xls_f)}' -> '{os.path.basename(csv_equiv)}'...")
                    convert_excel_to_csv(xls_f, csv_equiv)
        dummy_candidates = sorted([
            f for f in glob.glob(os.path.join(dummy_dir, "*.csv"))
            if not os.path.isdir(f)
        ])
        if not dummy_candidates:
            raise FileNotFoundError("No dummy .csv recording files found in dummy_recording/")
        dummy_path = dummy_candidates[-1]

    dummy = load_crashsoft(dummy_path, channel_filter=args.channels, sep=args.csv_sep,
                           decimal=args.csv_decimal, time_scale=args.csv_time_scale, unit=args.unit)
    print(f"Dummy    : {dummy_path}  ({len(dummy.names)} channels, {dummy.fs_hz:.0f} Hz, "
          f"{dummy.time_s[0]:.3f} .. {dummy.time_s[-1]:.3f} s)")
    for n, u in zip(dummy.names, dummy.units):
        print(f"   - {n:<24s} [{u}]")

    # --- Load Pressure Sensor if available ---
    pressure = None
    pressure_path = None
    linked_p_meta = meta.get("pressure_recording") or {}
    if not args.no_pressure:
        if args.pressure:
            pressure_path = args.pressure
            if not os.path.exists(pressure_path):
                if os.path.exists(os.path.join(PROJECT_ROOT, pressure_path)):
                    pressure_path = str(PROJECT_ROOT / pressure_path)
                elif os.path.exists(os.path.join(PROJECT_ROOT, "mat_recordings", pressure_path)):
                    pressure_path = str(PROJECT_ROOT / "mat_recordings" / pressure_path)
        elif linked_p_meta.get("frame_csv"):
            cand_p = linked_p_meta["frame_csv"]
            if os.path.exists(cand_p):
                pressure_path = cand_p
            else:
                relocated_p = PROJECT_ROOT / "mat_recordings" / os.path.basename(cand_p)
                if relocated_p.exists():
                    pressure_path = str(relocated_p)
                else:
                    pressure_path = find_default_pressure_csv()
        else:
            pressure_path = find_default_pressure_csv()
        if pressure_path and os.path.exists(pressure_path):
            pressure = load_pressure_recording(pressure_path)
            print(
                f"Pressure : {pressure_path}  ({len(pressure.time_s)} frames, {pressure.fs_hz:.2f} Hz, "
                f"{pressure.time_s[-1]:.2f} s, IMU1={len(pressure.imu1_time_s)}, IMU2={len(pressure.imu2_time_s)} samples)"
            )
            if pressure.events.get("has_fall_unloading"):
                ev_p = pressure.events
                print(
                    f"   - Load drop: {ev_p['initial_load_counts']:.1f} -> {ev_p['final_load_counts']:.1f} counts | "
                    f"onset={ev_p['unloading_onset_s']:.2f}s, peak_rate={ev_p['peak_unloading_s']:.2f}s "
                    f"({ev_p['peak_unloading_rate_counts_per_s']:.1f}/s), exit={ev_p['bed_exit_complete_s']:.2f}s"
                )

    # --- 1. Align Pressure Sensor <-> Radar (Direct Co-Trigger if recorded, else XCorr) ---
    radar_E = radar_motion_energy(frames, rng_res, args.rmin, rmax)
    t_d_act, d_act = dummy_activity(dummy, frame_T)

    # Detect if dummy recording has a massive floor-impact shock (>20g) after >1.5s of push/tipping
    dummy_peak_per_sample = np.max(np.abs(dummy.data_g), axis=0)
    impact_sample_idx = int(np.argmax(dummy_peak_per_sample))
    t_dummy_impact = float(dummy.time_s[impact_sample_idx])
    peak_dummy_g = float(dummy_peak_per_sample[impact_sample_idx])
    has_long_push_to_impact = (t_dummy_impact > 1.5) and (peak_dummy_g > 20.0)

    # Pre-impact tipping activity (clips the 100+ g floor shock so it doesn't blind tipping correlation)
    d_act_tipping = np.copy(d_act)
    if has_long_push_to_impact:
        pre_mask = t_d_act < (t_dummy_impact - 0.08)
        if np.any(pre_mask):
            cap_val = float(np.percentile(d_act[pre_mask], 99.0)) * 1.5
            d_act_tipping = np.minimum(d_act, cap_val)

    radar_tap = next((e["elapsed_s"] for e in events if e["label"] == "SYNC_TAP"), None)
    push_start = next((e["elapsed_s"] for e in events if e["label"] == "PUSH_START"), None)
    landed_floor = next((e["elapsed_s"] for e in events if e["label"] == "LANDED_FLOOR"), None)
    co_trig_p_start = linked_p_meta.get("started_radar_elapsed_s")

    result = {
        "radar_npz": os.path.basename(radar_path),
        "dummy_source": os.path.basename(dummy_path),
    }
    lags = scores = None

    if args.offset is not None:
        offset = args.offset
        result.update(method="manual")
    elif push_start is not None and has_long_push_to_impact:
        # Simplified Direct Push-Start Anchoring for full robot-push trials:
        # CrashSoft T0=0s is the push start (`PUSH_START` in radar), and floor impact is at t_dummy_impact.
        coarse = float(push_start)
        lo, hi = coarse - 0.25, coarse + 0.25
        if landed_floor is not None:
            # Ensure floor impact does not land after the human LANDED_FLOOR keypress
            hi = min(hi, float(landed_floor) - t_dummy_impact + 0.05)
        _, _, lags, scores = xcorr_offset(t_r, radar_E, t_d_act, d_act_tipping, 0.0, float(t_r[-1]))
        offset = coarse
        score = float(np.interp(offset, lags, np.nan_to_num(scores, nan=0.0)))
        print(
            f"Direct (Radar<->Dummy): anchored CrashSoft T0=0s to PUSH_START={push_start:.3f}s "
            f"(floor impact {peak_dummy_g:.1f}g at t_dummy={t_dummy_impact:.3f}s -> t_radar={offset + t_dummy_impact:.3f}s, "
            f"LANDED_FLOOR key={landed_floor:.3f}s)" if landed_floor is not None else
            f"Direct (Radar<->Dummy): anchored CrashSoft T0=0s to PUSH_START={push_start:.3f}s"
        )
        result.update(
            method="push_start_anchor",
            coarse_offset_s=round(coarse, 4),
            dummy_floor_impact_s=round(t_dummy_impact, 4),
            dummy_floor_impact_radar_s=round(offset + t_dummy_impact, 4),
            dummy_peak_g=round(peak_dummy_g, 2),
            xcorr_peak=round(score, 4),
        )
    else:
        full_lo, full_hi = 0.0, float(t_r[-1])
        _, _, lags, scores = xcorr_offset(t_r, radar_E, t_d_act, d_act, full_lo, full_hi)

        dummy_tap = args.dummy_tap_s if args.dummy_tap_s is not None else detect_first_spike(t_d_act, d_act)
        if radar_tap is not None and dummy_tap is not None:
            coarse = radar_tap - dummy_tap
            lo, hi = coarse - args.search_s, coarse + args.search_s
            print(f"Coarse (Radar<->Dummy): radar SYNC_TAP {radar_tap:.3f}s, dummy spike {dummy_tap:.3f}s "
                  f"-> offset {coarse:.3f}s")
        elif push_start is not None:
            coarse = push_start - (args.dummy_tap_s or 0.0)
            lo, hi = coarse - args.search_s, coarse + args.search_s
            print(f"Coarse (Radar<->Dummy): radar PUSH_START {push_start:.3f}s <-> CrashSoft T0=0s "
                  f"-> searching [{lo:.2f}, {hi:.2f}]s")
        else:
            coarse = None
            lo, hi = full_lo, full_hi
            print("Coarse (Radar<->Dummy): no SYNC_TAP/PUSH_START found -> full-range cross-correlation")

        in_win = (lags >= lo) & (lags <= hi) & ~np.isnan(scores)
        if np.any(in_win):
            masked_scores = np.where(in_win, scores, np.nan)
            best_idx = int(np.nanargmax(masked_scores))
            offset, score = float(lags[best_idx]), float(scores[best_idx])
        else:
            offset, score, _, _ = xcorr_offset(t_r, radar_E, t_d_act, d_act, lo, hi)

        result.update(method="xcorr", coarse_offset_s=coarse, radar_tap_s=radar_tap,
                      dummy_tap_s=dummy_tap, xcorr_peak=round(score, 4))
        print(f"Fine   (Radar<->Dummy): offset {offset:.3f}s (correlation r = {score:.3f})")
        if score < 0.5:
            print("[warn] weak correlation - check the plot, consider --dummy-tap-s or --offset")

    result.update(
        offset_s=round(offset, 4),
        crashsoft_T0_in_radar_time_s=round(offset, 4),
        note="t_radar = t_dummy + offset_s; radar frame resolution ~%.0f ms" % (frame_T * 1e3),
    )

    # --- 2. Align Pressure Sensor <-> Dummy & Radar ---
    pressure_offset = None
    lags_pr = scores_pr = None
    if pressure is not None:
        pr_lo = -float(pressure.time_s[-1]) * 0.5
        pr_hi = float(t_r[-1])
        offset_pr_direct, score_pr_direct, lags_pr, scores_pr = xcorr_offset(
            t_r, radar_E, pressure.time_s, pressure.activity, pr_lo, pr_hi, step=0.01, min_overlap=0.35
        )
        offset_pd, score_pd, _, _ = xcorr_pressure_dummy(
            pressure.time_s, pressure.activity, t_d_act, d_act_tipping, lag_min=-1.0, lag_max=float(pressure.time_s[-1])
        )
        offset_pr_implied = offset - offset_pd

        if args.pressure_offset is not None:
            pressure_offset = float(args.pressure_offset)
            p_method = "manual"
        elif co_trig_p_start is not None:
            # Direct hardware/software co-trigger recorded by record_fall_radar.py!
            pressure_offset = float(co_trig_p_start)
            p_method = "co_triggered_push_start"
            offset_pd = offset - pressure_offset
        else:
            # Fallback for legacy unlinked recordings: search Radar <-> Pressure around implied window
            search_center = offset_pr_implied
            in_p_win = (lags_pr >= search_center - args.search_s) & (lags_pr <= search_center + args.search_s) & ~np.isnan(scores_pr)
            if np.any(in_p_win):
                best_pr_idx = int(np.nanargmax(np.where(in_p_win, scores_pr, np.nan)))
                offset_pr_win = float(lags_pr[best_pr_idx])
                score_pr_win = float(scores_pr[best_pr_idx])
            else:
                offset_pr_win, score_pr_win = offset_pr_direct, score_pr_direct

            if score_pd >= 0.85 and abs(offset_pr_win - offset_pr_implied) <= 0.25:
                pressure_offset = 0.5 * (offset_pr_implied + offset_pr_win)
                p_method = "joint_xcorr_triangle"
            else:
                pressure_offset = offset_pr_win
                p_method = "xcorr_radar_pressure"

        r_at_chosen = float(np.interp(pressure_offset, lags_pr, np.nan_to_num(scores_pr, nan=0.0)))
        print(
            f"Sync   (Radar<->Press): pressure_offset = {pressure_offset:.3f}s [method={p_method}]"
        )

        p_events_radar = {}
        for k, v in pressure.events.items():
            if k.endswith("_s") and k != "unloading_duration_s" and isinstance(v, (int, float)):
                p_events_radar[k.replace("_s", "_radar_s")] = round(float(v + pressure_offset), 3)

        result["pressure_sync"] = {
            "pressure_csv": pressure.meta["frame_csv"],
            "imu_csv": pressure.meta["imu_csv"],
            "method": p_method,
            "pressure_offset_s": round(pressure_offset, 4),
            "pressure_to_dummy_offset_s": round(offset_pd, 4),
            "direct_radar_pressure_offset_s": round(offset_pr_direct, 4),
            "implied_radar_pressure_offset_s": round(offset_pr_implied, 4),
            "triangle_closure_error_s": round(abs(offset_pr_direct - offset_pr_implied), 4),
            "xcorr_pressure_dummy": round(score_pd, 4),
            "xcorr_radar_pressure": round(max(r_at_chosen, score_pr_direct), 4),
            "events_pressure_time": pressure.events,
            "events_radar_time": p_events_radar,
            "note": "t_radar = t_pressure + pressure_offset_s",
        }

    # --- Build synced dataset ---
    t_frames_dummy = t_r - offset
    f_mean, f_peak = per_frame_dummy(dummy, t_frames_dummy, frame_T)
    triax = group_triaxial(dummy)
    triax_names = list(triax.keys())
    triax_arr = np.vstack([triax[k] for k in triax_names])

    save_dict = dict(
        offset_s=offset,
        radar_time_s=t_r,
        radar_motion_energy=radar_E,
        dummy_time_radar_s=dummy.time_s + offset,
        dummy_data_g=dummy.data_g.astype(np.float32),
        dummy_names=np.array(dummy.names),
        dummy_frame_mean_g=f_mean.astype(np.float32),
        dummy_frame_peak_g=f_peak.astype(np.float32),
        triax_names=np.array(triax_names),
        triax_resultant_g=triax_arr.astype(np.float32),
    )

    if pressure is not None and pressure_offset is not None:
        t_frames_p = t_r - pressure_offset
        p_load, p_rate, p_cop_z, p_cop_l, p_pixels = per_frame_pressure(pressure, t_frames_p)
        save_dict.update(
            pressure_offset_s=pressure_offset,
            pressure_time_radar_s=pressure.time_s + pressure_offset,
            pressure_raw=pressure.raw.astype(np.float32),
            pressure_calibrated=pressure.calibrated.astype(np.float32),
            pressure_active_load=pressure.active_load.astype(np.float32),
            pressure_total_load=pressure.total_load.astype(np.float32),
            pressure_unloading_rate=pressure.unloading_rate.astype(np.float32),
            pressure_cop_zone=pressure.cop_zone.astype(np.float32),
            pressure_cop_lateral=pressure.cop_lateral.astype(np.float32),
            pressure_imu_angles_deg=pressure.imu_angles_deg.astype(np.float32),
            pressure_imu1_time_radar_s=pressure.imu1_time_s + pressure_offset,
            pressure_imu1_accel=pressure.imu1_accel.astype(np.float32),
            pressure_imu1_gyro=pressure.imu1_gyro.astype(np.float32),
            pressure_imu2_time_radar_s=pressure.imu2_time_s + pressure_offset,
            pressure_imu2_accel=pressure.imu2_accel.astype(np.float32),
            pressure_imu2_gyro=pressure.imu2_gyro.astype(np.float32),
            pressure_frame_total_load=p_load,
            pressure_frame_unloading_rate=p_rate,
            pressure_frame_cop_zone=p_cop_z,
            pressure_frame_cop_lateral=p_cop_l,
            pressure_frame_active_pixels=p_pixels,
        )

    outdir_path = Path(args.outdir)
    if not outdir_path.is_absolute():
        outdir_path = PROJECT_ROOT / outdir_path
    outdir_path.mkdir(parents=True, exist_ok=True)

    stem = os.path.splitext(os.path.basename(radar_path))[0]
    base = str(outdir_path / stem)
    out_npz = base + "_synced.npz"
    out_json = base + "_sync.json"
    np.savez_compressed(out_npz, **save_dict)
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print(f"Saved    : {out_npz}\nSaved    : {out_json}")

    if args.no_plot:
        return

    # --- Plot ---
    has_p = pressure is not None and pressure_offset is not None
    show_xcorr_panel = (lags is not None) and (result.get("method") == "xcorr")
    n_rows = (4 if has_p else 2) + (1 if show_xcorr_panel else 0)
    fig, ax = plt.subplots(n_rows, 1, figsize=(13, 2.75 * n_rows), sharex=True)
    x_min, x_max = 0.0, float(t_r[-1])

    # Panel 0: Aligned Normalized Activity Signals
    ax[0].plot(t_r, zscore_log(radar_E), lw=1.5, color="#1f77b4", label="Radar MTI motion energy")
    ax[0].plot(t_d_act + offset, zscore_log(d_act_tipping), lw=1.4, color="#ff7f0e", alpha=0.85, label="Dummy tipping/fall activity")
    if has_p:
        ax[0].plot(
            pressure.time_s + pressure_offset,
            zscore_log(pressure.activity),
            lw=1.5,
            color="#2ca02c",
            alpha=0.85,
            label="Pressure mat unloading + Bed IMU activity",
        )
        p_m_str = result["pressure_sync"]["method"]
        ax[0].set_title(
            f"1. Synchronized Multi-Sensor Timeline | Dummy T0 = {offset:.3f}s ({result.get('method')}) | "
            f"Pressure Start = {pressure_offset:.3f}s ({p_m_str})"
        )
    else:
        ax[0].set_title(f"1. Aligned Signals | offset = {offset:.3f} s")
    ax[0].set_ylabel("Normalized\nActivity [z]")
    ax[0].set_xlim(x_min, x_max)
    ax[0].legend(loc="upper left", fontsize=8, ncol=3)
    ax[0].grid(True, alpha=0.25)

    row_idx = 1
    if has_p:
        tp_rad = pressure.time_s + pressure_offset
        # Panel 1: Pressure Mat Total Load & Top Active Sensors
        ax_p = ax[row_idx]
        ax_p.plot(tp_rad, pressure.total_load, color="black", lw=2.0, label="Total Active Load (sum of 20 pixels)")
        top_sensors = np.argsort(pressure.active_load.max(axis=0))[::-1][:5]
        for s_idx in top_sensors:
            if pressure.active_load[:, s_idx].max() > 8.0:
                ax_p.plot(tp_rad, pressure.active_load[:, s_idx], lw=1.0, alpha=0.8, label=f"S{s_idx} (Zone {s_idx//5}, Col {s_idx%5})")
        ax_p_r = ax_p.twinx()
        ax_p_r.fill_between(tp_rad, 0, pressure.unloading_rate, color="crimson", alpha=0.18, label="Unloading rate (-dP/dt)")
        ax_p_r.plot(tp_rad, pressure.unloading_rate, color="crimson", lw=1.0, ls=":", alpha=0.7)
        ax_p_r.set_ylabel("-dP/dt [counts/s]", color="crimson", fontsize=8)
        ax_p_r.tick_params(axis="y", labelcolor="crimson", labelsize=8)

        ev_pr = result["pressure_sync"].get("events_radar_time", {})
        for k_ev, lbl_ev, col_ev in [
            ("unloading_onset_radar_s", "Unloading Onset", "#2ca02c"),
            ("peak_unloading_radar_s", "Peak -dP/dt", "crimson"),
            ("bed_exit_complete_radar_s", "Bed Exit (0 Load)", "purple"),
        ]:
            if k_ev in ev_pr:
                ax_p.axvline(ev_pr[k_ev], color=col_ev, ls="-.", lw=1.2, alpha=0.85)
                ax_p.text(ev_pr[k_ev], ax_p.get_ylim()[1] * 0.92, f" {lbl_ev}", color=col_ev, rotation=90, va="top", fontsize=7, fontweight="bold")

        ax_p.set_ylabel("Pressure Load\n[counts]")
        ax_p.set_title("2. BedGuard 20-Pixel Pressure Mat — Load Drop & Unloading Rate During Fall")
        ax_p.legend(loc="upper left", fontsize=7, ncol=3)
        ax_p.grid(True, alpha=0.25)
        row_idx += 1

        # Panel 2: Dual Bed IMUs (IMU 1 & IMU 2)
        ax_imu = ax[row_idx]
        for imu_id, t_i, acc_i, gyr_i, c_i in [
            (1, pressure.imu1_time_s, pressure.imu1_accel, pressure.imu1_gyro, "#1f77b4"),
            (2, pressure.imu2_time_s, pressure.imu2_accel, pressure.imu2_gyro, "#d62728"),
        ]:
            if len(t_i) > 0:
                n_rest = max(5, min(25, len(acc_i) // 3))
                acc_dev = np.linalg.norm(acc_i - np.median(acc_i[:n_rest], axis=0), axis=1)
                gyr_dev = np.linalg.norm(gyr_i - np.median(gyr_i[:n_rest], axis=0), axis=1)
                ax_imu.plot(t_i + pressure_offset, acc_dev, lw=1.3, color=c_i, label=f"Bed IMU {imu_id} |a - a_rest| [m/s²]")
                ax_imu.plot(t_i + pressure_offset, gyr_dev * 10.0, lw=1.0, ls="--", color=c_i, alpha=0.75, label=f"Bed IMU {imu_id} |ω| × 10 [rad/s]")
        ax_imu.set_ylabel("Bed IMU\n[m/s² | 10×rad/s]")
        ax_imu.set_title("3. Bed Frame IMUs (12.5 Hz) — Frame Recoil & Angular Motion During Push/Tip-Over")
        ax_imu.legend(loc="upper left", fontsize=7, ncol=2)
        ax_imu.grid(True, alpha=0.25)
        row_idx += 1

    # Dummy Resultant Accelerations
    ax_d = ax[row_idx]
    for k, name in enumerate(triax_names):
        ax_d.plot(dummy.time_s + offset, triax_arr[k], lw=0.9, label=name)
    if has_long_push_to_impact:
        t_imp_rad = offset + t_dummy_impact
        ax_d.axvline(t_imp_rad, color="crimson", ls=":", lw=1.2, alpha=0.85)
        ax_d.text(t_imp_rad - 0.05, peak_dummy_g * 0.92, f"Floor Impact ({peak_dummy_g:.0f} g) ", color="crimson", ha="right", va="top", fontsize=8, fontweight="bold")
    ax_d.set_xlim(x_min, x_max)
    ax_d.set_ylabel("Dummy |a| [g]")
    panel_num = row_idx + 1
    ax_d.set_title(f"{panel_num}. Crash-Test Dummy Triaxial Resultant Accelerations (20 kHz) on Radar Time Axis")
    if len(triax_names) <= 12:
        ax_d.legend(fontsize=7, ncol=3, loc="upper left")
    ax_d.grid(True, alpha=0.25)
    row_idx += 1

    # Draw radar event lines on all time-series panels
    for a_ in ax[:row_idx]:
        for e in events:
            a_.axvline(e["elapsed_s"], color="k", ls="--", lw=1.0, alpha=0.8)
            a_.text(e["elapsed_s"], a_.get_ylim()[1], f" {e['label']}", rotation=90, va="top", fontsize=7.5, fontweight="bold")

    # Cross-Correlation Search Panel (only shown for unlinked legacy trials using xcorr search)
    if show_xcorr_panel:
        ax_xc = ax[row_idx]
        ax_xc.plot(lags, scores, color="#1f77b4", lw=1.3, label=f"Radar <-> Dummy (peak at {offset:.2f}s)")
        ax_xc.axvline(offset, color="#1f77b4", lw=1.2)
        if has_p and lags_pr is not None:
            ax_xc.plot(lags_pr, scores_pr, color="#2ca02c", lw=1.3, alpha=0.85, label=f"Radar <-> Pressure (chosen {pressure_offset:.2f}s)")
            ax_xc.axvline(pressure_offset, color="#2ca02c", lw=1.2, ls="-.")
        for e in events:
            ax_xc.axvline(e["elapsed_s"], color="k", ls="--", lw=0.8, alpha=0.4)
        ax_xc.set_xlim(x_min, x_max)
        ax_xc.set_xlabel("Radar Time / Offset [s]")
        ax_xc.set_ylabel("Pearson r")
        ax_xc.set_title(f"{row_idx + 1}. Cross-Correlation Offset Search")
        ax_xc.legend(loc="upper left", fontsize=8)
        ax_xc.grid(True, alpha=0.25)
    else:
        ax[-1].set_xlabel("Radar Time [s]")

    for a_ in ax:
        a_.tick_params(labelbottom=True)

    plt.tight_layout()
    out_png = base + "_sync.png"
    plt.savefig(out_png, dpi=150)
    img_dir = PROJECT_ROOT / "Image"
    img_dir.mkdir(parents=True, exist_ok=True)
    img_copy = img_dir / os.path.basename(out_png)
    plt.savefig(img_copy, dpi=150)
    print(f"Plot     : {out_png} (and {img_copy})")

    backend = plt.get_backend().lower()
    is_interactive = backend not in ("agg", "cairo", "pdf", "ps", "svg", "template")
    if not args.no_show and is_interactive:
        plt.show()


if __name__ == "__main__":
    main()

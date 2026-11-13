# ===========================================================================
# Synchronise a radar fall trial (record_fall_radar.py) with dummy accelerometer
# data exported from MESSRING CrashSoft (M=BUS), ISO-MME or CSV export.
#
# Time bases:
#   radar : t_radar  = timestamps_perf_s   (0 = start of radar recording, PC clock)
#   dummy : t_dummy  = CrashSoft time      (0 = M=BUS trigger T0, own clock)
#   Goal  : find offset  so that   t_radar = t_dummy + offset
#
# Method:
#   1. Coarse : SYNC_TAP keypress in radar meta  <->  first spike in dummy accels
#               (or --dummy-tap-s / --offset given manually)
#   2. Fine   : cross-correlate a radar "motion energy" curve (MTI range-FFT energy)
#               with a dummy "activity" curve (deviation of all accels from rest),
#               searching around the coarse offset.
#
# Usage examples:
#   python sync_dummy_radar.py --dummy D:/CrashSoft/Export/FALL_003
#   python sync_dummy_radar.py --radar recordings/20261106_164327_trial.npz \
#          --dummy exports/FALL_003.csv --csv-time-scale 1e-3 --unit m/s^2
#   python sync_dummy_radar.py --dummy exports/FALL_003 --offset 2.315   # manual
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

from helpers.crashsoft_loader import load_crashsoft, group_triaxial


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
    # require overlap of at least min_overlap of the shorter recording
    fps = 1.0 / np.median(np.diff(t_r))
    n_needed = max(20, int(min_overlap * min(len(t_r), (t_d[-1] - t_d[0]) * fps)))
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
        raise RuntimeError("No overlap between radar and dummy data in the search range.")
    best = int(np.nanargmax(scores))
    return float(lags[best]), float(scores[best]), lags, scores


# ---------------------------------------------------------------------------
# Resampling dummy data onto radar frames (for labelling / ML features)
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


# ---------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description="Sync radar trial with CrashSoft dummy accelerometers")
    p.add_argument("--radar", default=None, help="radar .npz (default: latest in recordings/)")
    p.add_argument("--dummy", default=None, help="ISO-MME test folder / .mme file, or CSV/XLS export (default: latest in dummy_recording/)")
    p.add_argument("--channels", default=None, help="regex to select dummy channels, e.g. 'HEAD|CHST|PELV'")
    p.add_argument("--unit", default="g", help="CSV only: unit of accel columns (g or m/s^2)")
    p.add_argument("--csv-sep", default=None)
    p.add_argument("--csv-decimal", default=None)
    p.add_argument("--csv-time-scale", type=float, default=1.0, help="CSV only: 1e-3 if time is in ms")
    p.add_argument("--offset", type=float, default=None, help="skip estimation, use this offset [s]")
    p.add_argument("--dummy-tap-s", type=float, default=None, help="manual time of sync tap in CrashSoft time [s]")
    p.add_argument("--search-s", type=float, default=1.0, help="+/- search window around coarse offset [s]")
    p.add_argument("--rmin", type=float, default=0.3, help="radar: min range for motion energy [m]")
    p.add_argument("--rmax", type=float, default=None, help="radar: max range for motion energy [m]")
    p.add_argument("--no-plot", action="store_true", help="skip generating plots")
    p.add_argument("--no-show", action="store_true", help="save plot to file without opening interactive window")
    args = p.parse_args()

    radar_candidates = sorted([
        f for f in glob.glob(os.path.join(str(PROJECT_ROOT / "recordings"), "*.npz"))
        if not f.endswith("_synced.npz")
    ])
    if args.radar:
        radar_path = args.radar
        if not os.path.exists(radar_path) and os.path.exists(os.path.join(PROJECT_ROOT, radar_path)):
            radar_path = str(PROJECT_ROOT / radar_path)
    else:
        if not radar_candidates:
            raise FileNotFoundError("No raw radar trial .npz files found in recordings/")
        radar_path = radar_candidates[-1]

    radar, meta = load_radar(radar_path)
    frames = radar["frames"]
    t_r = radar["timestamps_perf_s"].astype(np.float64)
    fps = meta.get("mean_fps_hz") or 1.0 / np.median(np.diff(t_r))
    frame_T = 1.0 / fps
    rng_res = meta.get("actual_metrics", {}).get("range_resolution_m")
    rmax = args.rmax or meta.get("setup_geometry", {}).get("ceiling_to_floor_m", None)
    events = meta.get("events", [])
    print(f"Radar : {radar_path}  ({len(t_r)} frames, {fps:.2f} Hz, {t_r[-1]:.2f} s)")

    if args.dummy:
        dummy_path = args.dummy
        if not os.path.exists(dummy_path) and os.path.exists(os.path.join(PROJECT_ROOT, dummy_path)):
            dummy_path = str(PROJECT_ROOT / dummy_path)
    else:
        dummy_candidates = sorted([
            f for f in glob.glob(os.path.join(str(PROJECT_ROOT / "dummy_recording"), "*"))
            if not os.path.isdir(f) and f.lower().endswith((".csv", ".xls", ".xlsx", ".mme"))
        ])
        if not dummy_candidates:
            raise FileNotFoundError("No dummy recording files found in dummy_recording/")
        dummy_path = dummy_candidates[-1]

    dummy = load_crashsoft(dummy_path, channel_filter=args.channels, sep=args.csv_sep,
                           decimal=args.csv_decimal, time_scale=args.csv_time_scale, unit=args.unit)
    print(f"Dummy : {dummy_path}  ({len(dummy.names)} channels, {dummy.fs_hz:.0f} Hz, "
          f"{dummy.time_s[0]:.3f} .. {dummy.time_s[-1]:.3f} s)")
    for n, u in zip(dummy.names, dummy.units):
        print(f"   - {n:<24s} [{u}]")

    # --- signals used for alignment
    radar_E = radar_motion_energy(frames, rng_res, args.rmin, rmax)
    t_d_act, d_act = dummy_activity(dummy, frame_T)

    result = {"radar_npz": os.path.basename(radar_path), "dummy_source": os.path.basename(dummy_path)}
    lags = scores = None

    if args.offset is not None:
        offset = args.offset
        result.update(method="manual")
    else:
        # Full lag range for plotting the complete cross-correlation curve
        full_lo, full_hi = 0.0, float(t_r[-1])
        _, _, lags, scores = xcorr_offset(t_r, radar_E, t_d_act, d_act, full_lo, full_hi)

        # Coarse search window from SYNC_TAP (tap spike) or PUSH_START (strip trigger T0 = 0s)
        radar_tap = next((e["elapsed_s"] for e in events if e["label"] == "SYNC_TAP"), None)
        push_start = next((e["elapsed_s"] for e in events if e["label"] == "PUSH_START"), None)
        dummy_tap = args.dummy_tap_s if args.dummy_tap_s is not None else detect_first_spike(t_d_act, d_act)
        if radar_tap is not None and dummy_tap is not None:
            coarse = radar_tap - dummy_tap
            lo, hi = coarse - args.search_s, coarse + args.search_s
            print(f"Coarse: radar SYNC_TAP {radar_tap:.3f}s, dummy spike {dummy_tap:.3f}s "
                  f"-> offset {coarse:.3f}s")
        elif push_start is not None:
            # Strip triggers CrashSoft T0 = 0.0s when robot starts pushing
            coarse = push_start - (args.dummy_tap_s or 0.0)
            lo, hi = coarse - args.search_s, coarse + args.search_s
            print(f"Coarse: radar PUSH_START {push_start:.3f}s <-> CrashSoft T0=0s "
                  f"-> searching [{lo:.2f}, {hi:.2f}]s")
        else:
            coarse = None
            lo, hi = full_lo, full_hi
            print("Coarse: no SYNC_TAP/PUSH_START found -> full-range cross-correlation")

        in_win = (lags >= lo) & (lags <= hi) & ~np.isnan(scores)
        if np.any(in_win):
            masked_scores = np.where(in_win, scores, np.nan)
            best_idx = int(np.nanargmax(masked_scores))
            offset, score = float(lags[best_idx]), float(scores[best_idx])
        else:
            offset, score, _, _ = xcorr_offset(t_r, radar_E, t_d_act, d_act, lo, hi)

        result.update(method="xcorr", coarse_offset_s=coarse, radar_tap_s=radar_tap,
                      dummy_tap_s=dummy_tap, xcorr_peak=score)
        print(f"Fine  : offset {offset:.3f}s (correlation {score:.3f})")
        if score < 0.5:
            print("[warn] weak correlation - check the plot, consider --dummy-tap-s or --offset")

    result.update(offset_s=offset,
                  crashsoft_T0_in_radar_time_s=offset,
                  note="t_radar = t_dummy + offset_s; radar frame resolution ~%.0f ms" % (frame_T * 1e3))

    # --- build synced dataset
    t_frames_dummy = t_r - offset
    f_mean, f_peak = per_frame_dummy(dummy, t_frames_dummy, frame_T)
    triax = group_triaxial(dummy)
    triax_names = list(triax.keys())
    triax_arr = np.vstack([triax[k] for k in triax_names])

    base = os.path.splitext(radar_path)[0]
    out_npz = base + "_synced.npz"
    np.savez_compressed(
        out_npz,
        offset_s=offset,
        radar_time_s=t_r,
        radar_motion_energy=radar_E,
        dummy_time_radar_s=dummy.time_s + offset,   # dummy samples on radar time axis
        dummy_data_g=dummy.data_g.astype(np.float32),
        dummy_names=np.array(dummy.names),
        dummy_frame_mean_g=f_mean.astype(np.float32),   # (n_ch, n_frames)
        dummy_frame_peak_g=f_peak.astype(np.float32),   # (n_ch, n_frames)
        triax_names=np.array(triax_names),
        triax_resultant_g=triax_arr.astype(np.float32),
    )
    with open(base + "_sync.json", "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print(f"Saved : {out_npz}\nSaved : {base}_sync.json")

    if args.no_plot:
        return

    # --- plot
    n_rows = 3 if lags is not None else 2
    fig, ax = plt.subplots(n_rows, 1, figsize=(12, 3.2 * n_rows), sharex=True)
    x_min, x_max = 0.0, float(t_r[-1])

    ax[0].plot(t_r, zscore_log(radar_E), label="radar motion energy (MTI)")
    ax[0].plot(t_d_act + offset, zscore_log(d_act), alpha=0.7, label="dummy activity (all accels)")
    ax[0].set_title(f"Aligned signals, offset = {offset:.3f} s")
    ax[0].set_xlim(x_min, x_max)
    ax[0].legend(loc="upper left")

    for k, name in enumerate(triax_names):
        ax[1].plot(dummy.time_s + offset, triax_arr[k], lw=0.8, label=name)
    ax[1].set_xlim(x_min, x_max)
    ax[1].set_ylabel("|a| [g]")
    ax[1].set_xlabel("radar time [s]")
    ax[1].set_title("Dummy sensor resultants on radar time axis")
    if len(triax_names) <= 12:
        ax[1].legend(fontsize=7, ncol=3, loc="upper left")

    for a_ in ax[:2]:
        for e in events:
            a_.axvline(e["elapsed_s"], color="k", ls="--", lw=0.8)
            a_.text(e["elapsed_s"], a_.get_ylim()[1], e["label"], rotation=90, va="top", fontsize=7)
        a_.axvline(offset, color="r", lw=0.8)  # CrashSoft T0

    if lags is not None:
        ax[2].plot(lags, scores)
        for e in events:
            ax[2].axvline(e["elapsed_s"], color="k", ls="--", lw=0.8, alpha=0.5)
        ax[2].axvline(offset, color="r")
        ax[2].set_xlim(x_min, x_max)
        ax[2].set_xlabel("offset [s]")
        ax[2].set_ylabel("Pearson r")
        ax[2].set_title("Cross-correlation search")

    for a_ in ax:
        a_.tick_params(labelbottom=True)

    plt.tight_layout()
    plt.savefig(base + "_sync.png", dpi=120)
    print(f"Plot  : {base}_sync.png")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()

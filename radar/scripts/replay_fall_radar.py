# ===========================================================================
# Offline Analyzer & Visualizer for Recorded Bed-Fall Radar Trials
# Plots:
#   1. Static + Dynamic Range-Time Profile (Distance from ceiling vs. Time)
#   2. MTI Moving-Target Range-Time Profile (isolates moving dummy)
#   3. Micro-Doppler Velocity Spectrogram (Radial velocity vs. Time)
#   4. Optional interactive Range-Doppler Map playback (--play)
# ===========================================================================

import argparse
import glob
import json
import os
import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from scipy import signal

# Add project root to sys.path so 'helpers' package can always be found
PROJECT_ROOT = Path(__file__).resolve().parent.parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from helpers.DopplerAlgo import DopplerAlgo
from helpers.fft_spectrum import fft_spectrum


def find_latest_npz(outdir="recordings/radar_recordings"):
    target_dir = Path(outdir)
    if not target_dir.is_absolute():
        if (PROJECT_ROOT / outdir).exists():
            target_dir = PROJECT_ROOT / outdir
    # Exclude synchronization output archives (*_synced.npz)
    files = sorted([
        f for f in glob.glob(os.path.join(str(target_dir), "*.npz"))
        if not f.endswith("_synced.npz")
    ])
    if not files:
        raise FileNotFoundError(f"No raw trial .npz files found in '{target_dir}'.")
    return files[-1]


def load_trial(npz_path):
    data = np.load(npz_path)
    if "frames" not in data:
        archive_keys = list(data.keys())
        if npz_path.endswith("_synced.npz"):
            stem = os.path.basename(npz_path).replace("_synced.npz", ".npz")
            raw_candidate = str(PROJECT_ROOT / "recordings" / "radar_recordings" / stem)
            if not os.path.exists(raw_candidate):
                raw_candidate = npz_path.replace("_synced.npz", ".npz")
            if os.path.exists(raw_candidate):
                raise KeyError(
                    f"'{npz_path}' is a synchronization output (keys: {archive_keys}), not a raw radar recording. "
                    f"Please load the raw trial file instead: '{raw_candidate}'"
                )
        raise KeyError(
            f"Expected 'frames' array in '{npz_path}', but found keys: {archive_keys}. "
            f"Please ensure this file was recorded with record_fall_radar.py."
        )
    base = os.path.splitext(npz_path)[0]
    json_path = f"{base}_meta.json"
    meta = {}
    if os.path.exists(json_path):
        with open(json_path, "r", encoding="utf-8") as f:
            meta = json.load(f)
    return data, meta


def compute_trial_features(frames, meta, mti_alpha=0.6):
    """
    frames shape: (n_frames, n_rx, n_chirps, n_samples)
    Returns:
      - range_static_db: (n_samples, n_frames) static+dynamic range profile (no MTI)
      - range_mti_db:    (n_samples, n_frames) MTI-filtered moving-target range profile
      - doppler_time_db: (2*n_chirps, n_frames) micro-Doppler spectrogram across all ranges
      - rdm_list:        list of 2D Range-Doppler maps (antenna-averaged) in dB
    """
    n_frames, n_rx, n_chirps, n_samples = frames.shape

    try:
        r_win = signal.blackmanharris(n_samples).reshape(1, n_samples)
    except AttributeError:
        r_win = signal.windows.blackmanharris(n_samples).reshape(1, n_samples)

    doppler = DopplerAlgo(n_samples, n_chirps, n_rx, mti_alpha=mti_alpha)

    range_static_linear = np.zeros((n_samples, n_frames), dtype=np.float64)
    range_mti_linear = np.zeros((n_samples, n_frames), dtype=np.float64)
    doppler_time_linear = np.zeros((2 * n_chirps, n_frames), dtype=np.float64)
    rdm_list = []

    for f_idx in range(n_frames):
        # 1. Static+Dynamic Range FFT (no MTI, averaged across chirps & RX antennas)
        spec_acc = np.zeros(n_samples, dtype=np.float64)
        rdm_acc = np.zeros((n_samples, 2 * n_chirps), dtype=np.float64)

        for rx in range(n_rx):
            mat = frames[f_idx, rx, :, :]
            r_fft = fft_spectrum(mat, r_win)  # (n_chirps, n_samples)
            spec_acc += np.mean(np.abs(r_fft), axis=0)

            # 2. MTI + 2D Range-Doppler Map
            rdm_complex = doppler.compute_doppler_map(mat, rx)  # (n_samples, 2*n_chirps)
            rdm_acc += np.abs(rdm_complex)

        spec_acc /= n_rx
        rdm_acc /= n_rx

        range_static_linear[:, f_idx] = spec_acc
        range_mti_linear[:, f_idx] = np.mean(rdm_acc, axis=1)
        # Max over range bins (skip first 2 bins = direct leakage) for micro-Doppler spectrogram
        doppler_time_linear[:, f_idx] = np.max(rdm_acc[2:, :], axis=0)
        rdm_list.append(20.0 * np.log10(np.maximum(rdm_acc, 1e-12)))

    range_static_db = 20.0 * np.log10(np.maximum(range_static_linear, 1e-12))
    range_mti_db = 20.0 * np.log10(np.maximum(range_mti_linear, 1e-12))
    doppler_time_db = 20.0 * np.log10(np.maximum(doppler_time_linear, 1e-12))

    return range_static_db, range_mti_db, doppler_time_db, rdm_list


def draw_events(ax, events, y_top):
    colors = {
        "SYNC_TAP": "cyan",
        "PUSH_START": "lime",
        "FALLING": "yellow",
        "LANDED_FLOOR": "magenta",
        "ON_BED_STATIC": "white",
        "RESET": "orange",
    }
    for ev in events:
        t = ev["elapsed_s"]
        lbl = ev["label"]
        c = colors.get(lbl, "white")
        ax.axvline(t, color=c, linestyle="--", linewidth=1.5, alpha=0.9)
        ax.text(
            t, y_top, f" {lbl}",
            color=c, fontsize=8, fontweight="bold",
            rotation=90, va="top", ha="left",
            bbox=dict(boxstyle="round,pad=0.15", facecolor="black", alpha=0.5, edgecolor="none")
        )


def main():
    parser = argparse.ArgumentParser(description="Analyze & replay recorded fall radar .npz file.")
    parser.add_argument(
        "file", nargs="?", default=None,
        help="Path to .npz file (default: latest recording in recordings/radar_recordings/)"
    )
    parser.add_argument(
        "--play", action="store_true",
        help="Also play back interactive 2D Range-Doppler maps frame by frame"
    )
    args = parser.parse_args()

    if args.file:
        npz_path = args.file
        if not os.path.exists(npz_path):
            if os.path.exists(os.path.join(PROJECT_ROOT, npz_path)):
                npz_path = str(PROJECT_ROOT / npz_path)
            elif os.path.exists(os.path.join(PROJECT_ROOT, "recordings", "radar_recordings", npz_path)):
                npz_path = str(PROJECT_ROOT / "recordings" / "radar_recordings" / npz_path)
    else:
        npz_path = find_latest_npz("recordings/radar_recordings")
    print(f"Loading recording: {npz_path}")
    data, meta = load_trial(npz_path)

    frames = data["frames"]
    ts_perf = data["timestamps_perf_s"]
    ts_utc = data["timestamps_utc_s"]

    n_frames, n_rx, n_chirps, n_samples = frames.shape
    max_range_m = meta.get("actual_metrics", {}).get("max_range_m", 3.84)
    max_speed_m_s = meta.get("actual_metrics", {}).get("max_speed_m_s", 4.0)
    ceiling_h = meta.get("setup_geometry", {}).get("ceiling_to_floor_m", 2.5)
    events = meta.get("events", [])
    trial_tag = meta.get("trial_tag", os.path.basename(npz_path))

    print(f"Frames: {n_frames} | Shape: {frames.shape} | Duration: {ts_perf[-1]:.2f}s | Events: {len(events)}")
    for ev in events:
        print(f"  Event {ev['label']:<14} at t={ev['elapsed_s']:7.3f}s (UTC: {ev['timestamp_utc_s']:.6f})")

    range_static_db, range_mti_db, doppler_time_db, rdm_list = compute_trial_features(frames, meta)

    t_min, t_max = float(ts_perf[0]), float(ts_perf[-1])

    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    fig.canvas.manager.set_window_title(f"Fall Radar Summary - {trial_tag}")

    # 1. Static+Dynamic Range-Time (shows dummy even when stationary on bed or floor!)
    im0 = axes[0].imshow(
        range_static_db,
        aspect="auto",
        cmap="inferno",
        origin="upper",  # 0m at top (ceiling), floor at bottom!
        extent=(t_min, t_max, max_range_m, 0.0),
        vmin=np.percentile(range_static_db, 10),
        vmax=np.percentile(range_static_db, 99.5),
    )
    axes[0].axhline(ceiling_h, color="deepskyblue", linestyle=":", linewidth=1.2, label=f"Floor ({ceiling_h}m)")
    axes[0].set_ylabel("Distance from Ceiling (m)")
    axes[0].set_title(f"[{trial_tag}] 1. Raw Range-Time Profile (0m = Ceiling, {ceiling_h}m = Floor beneath sensor)")
    axes[0].legend(loc="lower right", fontsize=8)
    draw_events(axes[0], events, 0.25)
    fig.colorbar(im0, ax=axes[0], label="dB")

    # 2. MTI Moving-Target Range-Time (highlights movement trajectory from bed -> floor)
    im1 = axes[1].imshow(
        range_mti_db,
        aspect="auto",
        cmap="hot",
        origin="upper",
        extent=(t_min, t_max, max_range_m, 0.0),
        vmin=np.percentile(range_mti_db, 15),
        vmax=np.percentile(range_mti_db, 99.5),
    )
    axes[1].axhline(ceiling_h, color="deepskyblue", linestyle=":", linewidth=1.2)
    axes[1].set_ylabel("Distance from Ceiling (m)")
    axes[1].set_title("2. MTI Moving-Target Range-Time (Static bed clutter removed)")
    draw_events(axes[1], events, 0.25)
    fig.colorbar(im1, ax=axes[1], label="dB")

    # 3. Micro-Doppler Velocity Spectrogram (+v = falling downward away from ceiling sensor)
    im2 = axes[2].imshow(
        doppler_time_db,
        aspect="auto",
        cmap="magma",
        origin="lower",
        extent=(t_min, t_max, -max_speed_m_s, max_speed_m_s),
        vmin=np.percentile(doppler_time_db, 15),
        vmax=np.percentile(doppler_time_db, 99.5),
    )
    axes[2].axhline(0.0, color="white", linestyle=":", linewidth=0.8)
    axes[2].set_ylabel("Radial Speed (m/s)\n(+ = Falling Down)")
    axes[2].set_xlabel("Elapsed Time (s)")
    axes[2].set_title("3. Micro-Doppler Velocity Spectrogram (+speed = moving away from ceiling toward floor)")
    draw_events(axes[2], events, max_speed_m_s * 0.9)
    fig.colorbar(im2, ax=axes[2], label="dB")

    plt.tight_layout()
    plt.show()

    if args.play:
        fig_play, ax_play = plt.subplots(figsize=(6, 5))
        fig_play.canvas.manager.set_window_title(f"RDM Playback - {trial_tag}")
        vmin = np.percentile(rdm_list, 10)
        vmax = np.percentile(rdm_list, 99.8)
        im_play = ax_play.imshow(
            rdm_list[0],
            cmap="hot",
            origin="upper",
            aspect="auto",
            extent=(-max_speed_m_s, max_speed_m_s, max_range_m, 0.0),
            vmin=vmin,
            vmax=vmax,
        )
        ax_play.axhline(ceiling_h, color="deepskyblue", linestyle=":", linewidth=1.2, label=f"Floor ({ceiling_h}m)")
        ax_play.set_xlabel("Radial Velocity (m/s) [+ = Falling Down]")
        ax_play.set_ylabel("Distance from Ceiling (m)")
        fig_play.colorbar(im_play, ax=ax_play, label="Magnitude (dB)")
        for idx, rdm in enumerate(rdm_list):
            if not plt.fignum_exists(fig_play.number):
                break
            im_play.set_data(rdm)
            ax_play.set_title(f"Frame {idx}/{n_frames - 1} | t = {ts_perf[idx]:.2f} s")
            plt.pause(max(0.01, (ts_perf[-1] - ts_perf[0]) / max(n_frames, 1)))
        plt.close(fig_play)


if __name__ == "__main__":
    main()

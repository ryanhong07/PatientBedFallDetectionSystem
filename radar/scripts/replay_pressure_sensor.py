#!/usr/bin/env python3
# ============================================================================
# Replay & Inspect Recorded BedGuard 20-Pixel Pressure Mat + Dual Bed IMUs
# ============================================================================
# Usage:
#   python scripts/replay_pressure_sensor.py
#   python scripts/replay_pressure_sensor.py -i mat_recordings/bed_recording_2026-11-12_18-36-01.csv
# ============================================================================

import argparse
import glob
import os
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button

PROJECT_ROOT = Path(__file__).resolve().parent.parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from helpers.pressure_loader import load_pressure_recording


BED_STATE_NAMES = {0: "EMPTY (0)", 1: "SITTING (1)", 2: "LYING (2)", 3: "STARTING (3)"}


def find_latest_pressure_csv() -> str:
    rec_dir = PROJECT_ROOT / "recordings" / "mat_recordings"
    candidates = sorted([
        f for f in glob.glob(os.path.join(str(rec_dir), "bed_recording_*.csv"))
        if not f.endswith("_imu.csv")
    ])
    if not candidates:
        raise FileNotFoundError(f"No bed_recording_*.csv files found in {rec_dir}")
    return candidates[-1]


def parse_args():
    parser = argparse.ArgumentParser(description="Interactive replay of BedGuard 20-pixel pressure mat & IMU recordings.")
    parser.add_argument(
        "-i", "--input", type=str, default="",
        help="Path to bed_recording_*.csv file (if omitted, loads the latest recording in recordings/mat_recordings/)"
    )
    parser.add_argument(
        "--raw", action="store_true",
        help="Start heatmap in Raw mode instead of Calibrated mode"
    )
    return parser.parse_args()


def main():
    args = parse_args()

    csv_path = args.input
    if not csv_path:
        csv_path = find_latest_pressure_csv()
        print(f"Auto-selected latest pressure recording: {csv_path}")
    elif not os.path.exists(csv_path):
        alt = PROJECT_ROOT / csv_path
        if alt.exists():
            csv_path = str(alt)
        else:
            alt2 = PROJECT_ROOT / "recordings" / "mat_recordings" / csv_path
            if alt2.exists():
                csv_path = str(alt2)

    p = load_pressure_recording(csv_path)
    n_frames = len(p.time_s)
    marked_events = p.events.get("marked_events", [])

    print("=" * 72)
    print(f"Loaded Pressure Mat : {p.meta['frame_csv']}")
    print(f"Companion IMU File  : {p.meta['imu_csv']}")
    print(f"Frames              : {n_frames} ({p.fs_hz:.2f} Hz, duration: {p.time_s[-1]:.2f} s)")
    print(f"IMU Samples         : IMU1={len(p.imu1_time_s)}, IMU2={len(p.imu2_time_s)}")
    if marked_events:
        print(f"Marked Events ({len(marked_events)})   :")
        for ev in marked_events:
            print(f"  - {ev['label']:<14s} at frame {ev['frame_idx']:<4d} (t = {ev['elapsed_s']:.3f} s)")
    if p.events.get("has_fall_unloading"):
        print(
            f"Unloading Detected  : {p.events['initial_load_counts']:.1f} -> {p.events['final_load_counts']:.1f} counts | "
            f"onset={p.events['unloading_onset_s']:.2f}s, peak={p.events['peak_unloading_s']:.2f}s, "
            f"exit={p.events['bed_exit_complete_s']:.2f}s"
        )
    print("=" * 72)

    # Reshape 20 sensors into 4 strips (rows: Zone 0 Head -> Zone 3 Foot) x 5 columns (Left -> Right)
    calib_grid = p.calibrated.reshape(n_frames, 4, 5)
    raw_grid = p.raw.reshape(n_frames, 4, 5)
    use_raw = [bool(args.raw)]

    fig = plt.figure(figsize=(15, 9))
    fig.canvas.manager.set_window_title(f"Pressure Sensor Replay - {p.meta['frame_csv']}")
    plt.subplots_adjust(left=0.06, right=0.96, top=0.91, bottom=0.14, wspace=0.24, hspace=0.34)

    ax_map = fig.add_subplot(2, 2, 1)
    ax_load = fig.add_subplot(2, 2, 2)
    ax_cop = fig.add_subplot(2, 2, 3)
    ax_imu = fig.add_subplot(2, 2, 4)

    # --- 1. Top-Left: 4x5 Spatial Bed Heatmap ---
    def get_current_grid(idx):
        return raw_grid[idx] if use_raw[0] else calib_grid[idx]

    vmin_c, vmax_c = -15.0, max(50.0, float(np.percentile(p.calibrated, 99.5)))
    vmin_r, vmax_r = 0.0, max(60.0, float(np.percentile(p.raw, 99.5)))

    im_map = ax_map.imshow(
        get_current_grid(0),
        cmap="YlOrRd",
        vmin=vmin_r if use_raw[0] else vmin_c,
        vmax=vmax_r if use_raw[0] else vmax_c,
        aspect="auto",
    )
    cbar = fig.colorbar(im_map, ax=ax_map, pad=0.02)
    cbar.set_label("Raw Counts" if use_raw[0] else "Calibrated Counts (>0 = Active)")

    ax_map.set_xticks(range(5))
    ax_map.set_xticklabels(["Col 0\n(Left Edge)", "Col 1", "Col 2\n(Center)", "Col 3", "Col 4\n(Right Edge)"], fontsize=8.5)
    ax_map.set_yticks(range(4))
    ax_map.set_yticklabels(["Zone 0 (Head)", "Zone 1 (Upper)", "Zone 2 (Pelvis)", "Zone 3 (Foot)"], fontsize=9)

    cell_texts = []
    for r in range(4):
        row_t = []
        for c in range(5):
            s_idx = r * 5 + c
            val = get_current_grid(0)[r, c]
            txt = ax_map.text(
                c, r, f"S{s_idx}\n{val:.1f}",
                ha="center", va="center", fontsize=8, fontweight="bold",
                color="white" if val > 60 else "black"
            )
            row_t.append(txt)
        cell_texts.append(row_t)

    # Plot Center of Pressure (CoP) marker on the 4x5 grid
    cop_dot, = ax_map.plot(
        [p.cop_lateral[0]], [p.cop_zone[0]],
        marker="*", markersize=15, color="cyan", markeredgecolor="black",
        linestyle="None", label="Center of Pressure (CoP)"
    )
    ax_map.legend(loc="lower right", fontsize=8)

    # --- 2. Top-Right: Total Bed Load & Unloading Rate ---
    ax_load.plot(p.time_s, p.total_load, color="tab:green", lw=2.0, label="Total Active Load (counts)")
    ax_load.plot(p.time_s, p.total_raw, color="darkgreen", lw=1.0, alpha=0.5, ls="--", label="Total Raw Sum")
    ax_load.set_xlabel("Time (s)")
    ax_load.set_ylabel("Total Load (counts)", color="tab:green")
    ax_load.grid(True, alpha=0.3)

    ax_rate = ax_load.twinx()
    ax_rate.fill_between(p.time_s, 0, p.unloading_rate, color="crimson", alpha=0.22, label="Unloading Rate (-dP/dt)")
    ax_rate.set_ylabel("Unloading Rate (counts/s)", color="crimson")

    # --- 3. Bottom-Left: Center of Pressure (CoP) & Bed State ---
    ax_cop.plot(p.time_s, p.cop_lateral, color="tab:purple", lw=1.6, label="Lateral CoP (0=Left .. 4=Right)")
    ax_cop.plot(p.time_s, p.cop_zone, color="tab:brown", lw=1.6, ls="--", label="Zone CoP (0=Head .. 3=Foot)")
    ax_cop.step(p.time_s, p.bed_state, where="post", color="teal", lw=1.3, alpha=0.7, label="Bed State (0=Empty,1=Sit,2=Lie)")
    ax_cop.set_xlabel("Time (s)")
    ax_cop.set_ylabel("Grid Position / State")
    ax_cop.set_ylim(-0.3, 4.3)
    ax_cop.grid(True, alpha=0.3)
    ax_cop.legend(loc="upper right", fontsize=8)
    ax_cop.set_title("Spatial Center of Pressure & Bed State")

    # --- 4. Bottom-Right: Bed IMUs (Accel Activity & Tilt Angles) ---
    if len(p.imu1_time_s) > 0:
        a1_dyn = np.linalg.norm(p.imu1_accel - np.median(p.imu1_accel[:min(15, len(p.imu1_accel))], axis=0), axis=1)
        ax_imu.plot(p.imu1_time_s, a1_dyn, color="tab:orange", lw=1.4, label="IMU 1 ||a - a0|| (m/s²)")
    if len(p.imu2_time_s) > 0:
        a2_dyn = np.linalg.norm(p.imu2_accel - np.median(p.imu2_accel[:min(15, len(p.imu2_accel))], axis=0), axis=1)
        ax_imu.plot(p.imu2_time_s, a2_dyn, color="tab:blue", lw=1.4, label="IMU 2 ||a - a0|| (m/s²)")
    ax_imu.plot(p.time_s, p.activity * 0.5, color="black", lw=1.0, alpha=0.5, ls=":", label="Combined Activity Envelope")
    ax_imu.set_xlabel("Time (s)")
    ax_imu.set_ylabel("Dynamic Accel (m/s²)")
    ax_imu.grid(True, alpha=0.3)
    ax_imu.legend(loc="upper right", fontsize=8)
    ax_imu.set_title("Bed Frame Vibration (Dual LSM6DS3TR-C IMUs @ 12.5 Hz)")

    # Draw vertical event markers across all 3 timeline plots
    timeline_axes = (ax_load, ax_cop, ax_imu)
    for ev in marked_events:
        t_ev = ev["elapsed_s"]
        col = "red" if "PUSH" in ev["label"] else ("magenta" if "LAND" in ev["label"] else "dodgerblue")
        for ax in timeline_axes:
            ax.axvline(t_ev, color=col, ls="--", lw=1.6, alpha=0.85)
        ax_load.text(t_ev + 0.08, ax_load.get_ylim()[1] * 0.88, ev["label"], color=col, fontsize=8.5, fontweight="bold", rotation=90, va="top")

    if p.events.get("has_fall_unloading"):
        for k, lbl, col in [
            ("unloading_onset_s", "Onset", "darkorange"),
            ("peak_unloading_s", "Peak -dP/dt", "crimson"),
            ("bed_exit_complete_s", "Empty", "purple"),
        ]:
            t_ev = p.events[k]
            for ax in timeline_axes:
                ax.axvline(t_ev, color=col, ls=":", lw=1.3, alpha=0.75)

    ax_load.legend(loc="upper left", fontsize=8)
    ax_load.set_title("Total Bed Pressure Load & Unloading Rate")

    # Moving time cursors
    cursor_load = ax_load.axvline(p.time_s[0], color="red", lw=1.8)
    cursor_cop = ax_cop.axvline(p.time_s[0], color="red", lw=1.8)
    cursor_imu = ax_imu.axvline(p.time_s[0], color="red", lw=1.8)

    title_text = fig.suptitle("", fontsize=12, fontweight="bold")

    def update_frame(idx):
        idx = int(np.clip(idx, 0, n_frames - 1))
        t_cur = p.time_s[idx]
        grid = get_current_grid(idx)
        im_map.set_data(grid)
        im_map.set_clim(vmin_r if use_raw[0] else vmin_c, vmax_r if use_raw[0] else vmax_c)

        for r in range(4):
            for c in range(5):
                s_idx = r * 5 + c
                val = grid[r, c]
                is_active = p.calibrated[idx, s_idx] > 0
                cell_texts[r][c].set_text(f"S{s_idx}\n{val:.1f}")
                cell_texts[r][c].set_color("white" if val > 65 else ("darkred" if is_active else "black"))

        cop_dot.set_data([p.cop_lateral[idx]], [p.cop_zone[idx]])
        cursor_load.set_xdata([t_cur, t_cur])
        cursor_cop.set_xdata([t_cur, t_cur])
        cursor_imu.set_xdata([t_cur, t_cur])

        mode_str = "RAW" if use_raw[0] else "CALIBRATED"
        state_str = BED_STATE_NAMES.get(int(p.bed_state[idx]), str(p.bed_state[idx]))
        active_cnt = int(np.sum(p.calibrated[idx] > 0))
        ax_map.set_title(f"20-Pixel Bed Heatmap ({mode_str}) | Active Pixels: {active_cnt}/20")

        title_text.set_text(
            f"{p.meta['frame_csv']}  |  Frame {idx}/{n_frames - 1}  |  t = {t_cur:.2f} s  |  "
            f"State: {state_str}  |  Load: {p.total_load[idx]:.1f}"
        )
        fig.canvas.draw_idle()

    # --- Interactive Controls (Slider + Play/Pause + Step + Mode Toggle) ---
    ax_slider = plt.axes([0.14, 0.04, 0.52, 0.03])
    slider = Slider(ax_slider, "Frame", 0, n_frames - 1, valinit=0, valstep=1)

    ax_prev = plt.axes([0.70, 0.035, 0.06, 0.04])
    ax_play = plt.axes([0.77, 0.035, 0.08, 0.04])
    ax_next = plt.axes([0.86, 0.035, 0.06, 0.04])
    ax_mode = plt.axes([0.02, 0.035, 0.07, 0.04])

    btn_prev = Button(ax_prev, "< Prev")
    btn_play = Button(ax_play, "Play")
    btn_next = Button(ax_next, "Next >")
    btn_mode = Button(ax_mode, "Calib/Raw")

    playing = [False]
    interval_ms = max(20, int(round(1000.0 * p.dt_s)))
    timer = fig.canvas.new_timer(interval=interval_ms)

    def on_slider(val):
        update_frame(int(val))

    def step_next(_=None):
        nxt = (int(slider.val) + 1) % n_frames
        slider.set_val(nxt)

    def step_prev(_=None):
        prv = (int(slider.val) - 1) % n_frames
        slider.set_val(prv)

    def toggle_play(_=None):
        playing[0] = not playing[0]
        if playing[0]:
            btn_play.label.set_text("Pause")
            timer.start()
        else:
            btn_play.label.set_text("Play")
            timer.stop()
        fig.canvas.draw_idle()

    def toggle_mode(_=None):
        use_raw[0] = not use_raw[0]
        cbar.set_label("Raw Counts" if use_raw[0] else "Calibrated Counts (>0 = Active)")
        update_frame(int(slider.val))

    timer.add_callback(step_next)
    slider.on_changed(on_slider)
    btn_next.on_clicked(step_next)
    btn_prev.on_clicked(step_prev)
    btn_play.on_clicked(toggle_play)
    btn_mode.on_clicked(toggle_mode)

    update_frame(0)
    plt.show()


if __name__ == "__main__":
    main()

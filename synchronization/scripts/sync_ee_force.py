"""Clean, filter, correlate, plot, and synchronize UR10e end-effector pose and
6-axis GSV force/torque recordings (standalone — does not touch radar/dummy/mat).

Usage:
    python synchronization/scripts/sync_ee_force.py
    python synchronization/scripts/sync_ee_force.py --trial 0 --lag 0.0 --rate-hz 50 --cutoff-hz 2.5
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import tempfile
from pathlib import Path


# ---------------------------------------------------------------------------
# Pure-Python signal processing helpers (no external dependencies required)
# ---------------------------------------------------------------------------

def linear_interp(t_src: list[float], y_src: list[float], t_grid: list[float]) -> list[float]:
    out: list[float] = []
    n = len(t_src)
    j = 0
    for tg in t_grid:
        if tg <= t_src[0]:
            out.append(y_src[0])
        elif tg >= t_src[-1]:
            out.append(y_src[-1])
        else:
            while j < n - 2 and t_src[j + 1] < tg:
                j += 1
            t0, t1 = t_src[j], t_src[j + 1]
            alpha = (tg - t0) / (t1 - t0) if t1 > t0 else 0.0
            out.append(y_src[j] + alpha * (y_src[j + 1] - y_src[j]))
    return out


def butter_lowpass_zero_phase(y: list[float], fs: float, cutoff_hz: float) -> list[float]:
    """Zero-phase 2nd-order Butterworth low-pass filter (forward-backward, filtfilt-style)."""
    n = len(y)
    if cutoff_hz <= 0 or cutoff_hz >= 0.5 * fs or n < 6:
        return list(y)

    wc = math.tan(math.pi * cutoff_hz / fs)
    k = wc * wc
    q = math.sqrt(2.0) * wc
    norm = 1.0 / (1.0 + q + k)
    b0 = k * norm
    b1 = 2.0 * b0
    b2 = b0
    a1 = 2.0 * (k - 1.0) * norm
    a2 = (1.0 - q + k) * norm

    def iir_pass(sig: list[float]) -> list[float]:
        out = [0.0] * len(sig)
        # Steady-state initialization at sig[0]
        x1 = x2 = sig[0]
        y1 = y2 = sig[0]
        for i, x0 in enumerate(sig):
            y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            out[i] = y0
            x2, x1 = x1, x0
            y2, y1 = y1, y0
        return out

    # Odd-reflected padding to prevent edge transients
    pad = min(20, n - 1)
    left = [2.0 * y[0] - y[i] for i in range(pad, 0, -1)]
    right = [2.0 * y[-1] - y[n - 1 - i] for i in range(1, pad + 1)]
    padded = left + list(y) + right

    fwd = iir_pass(padded)
    bwd = iir_pass(fwd[::-1])[::-1]
    return bwd[pad : pad + n]


def moving_average(y: list[float], win: int) -> list[float]:
    if win <= 1:
        return list(y)
    half = win // 2
    n = len(y)
    out: list[float] = []
    for i in range(n):
        a = max(0, i - half)
        b = min(n, i + half + 1)
        out.append(sum(y[a:b]) / (b - a))
    return out


def central_diff(t: list[float], y: list[float]) -> list[float]:
    n = len(y)
    if n < 2:
        return [0.0] * n
    d = [0.0] * n
    for i in range(1, n - 1):
        dt = t[i + 1] - t[i - 1]
        d[i] = (y[i + 1] - y[i - 1]) / dt if dt > 0 else 0.0
    dt0 = t[1] - t[0]
    d[0] = (y[1] - y[0]) / dt0 if dt0 > 0 else 0.0
    dtn = t[-1] - t[-2]
    d[-1] = (y[-1] - y[-2]) / dtn if dtn > 0 else 0.0
    return d


def pearson_r(a: list[float], b: list[float]) -> float:
    n = len(a)
    if n < 5:
        return 0.0
    ma = sum(a) / n
    mb = sum(b) / n
    num = sum((x - ma) * (y - mb) for x, y in zip(a, b))
    da = math.sqrt(sum((x - ma) ** 2 for x in a))
    db = math.sqrt(sum((y - mb) ** 2 for y in b))
    return num / (da * db) if da > 0 and db > 0 else 0.0


def xcorr_curve(
    a: list[float], b: list[float], dt: float, max_lag_s: float = 1.0
) -> tuple[list[float], list[float], float, float]:
    max_shift = int(round(max_lag_s / dt))
    lags: list[float] = []
    rs: list[float] = []
    best_r = 0.0
    best_lag = 0.0
    for s in range(-max_shift, max_shift + 1):
        if s >= 0:
            aa = a[s:]
            bb = b[: len(b) - s]
        else:
            aa = a[: len(a) + s]
            bb = b[-s:]
        r = pearson_r(aa, bb)
        lag = round(s * dt, 6)
        lags.append(lag)
        rs.append(r)
        if abs(r) > abs(best_r):
            best_r = r
            best_lag = lag
    return lags, rs, best_lag, best_r


def percentile(vals: list[float], p: float) -> float:
    s = sorted(vals)
    k = (len(s) - 1) * p
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return s[int(k)]
    return s[f] * (c - k) + s[c] * (k - f)


def nice_sym_limit(series_list: list[list[float]], min_lim: float) -> float:
    peak = max((abs(v) for s in series_list for v in s), default=min_lim)
    peak = max(peak * 1.25, min_lim)
    exp = math.floor(math.log10(peak))
    base = 10.0 ** exp
    for step in (1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0):
        if step * base >= peak:
            return round(step * base, 10)
    return round(10.0 * base, 10)


# ---------------------------------------------------------------------------
# Loading & Cleaning
# ---------------------------------------------------------------------------

def load_and_clean_pose(path: Path) -> tuple[list[dict[str, float]], dict]:
    with path.open("r", newline="") as f:
        rows = list(csv.DictReader(f))

    raw_count = len(rows)
    cleaned: list[dict[str, float]] = []
    last_stamp = None
    for r in rows:
        stamp = float(r["stamp_sec"])
        if last_stamp is None or stamp > last_stamp:
            cleaned.append(
                {
                    "stamp_sec": stamp,
                    "x_mm": float(r["x"]),
                    "y_mm": float(r["y"]),
                    "z_mm": float(r["z"]),
                    "qx": float(r["qx"]),
                    "qy": float(r["qy"]),
                    "qz": float(r["qz"]),
                    "qw": float(r["qw"]),
                }
            )
            last_stamp = stamp

    t = [r["stamp_sec"] for r in cleaned]
    x = [r["x_mm"] for r in cleaned]
    dts = [t[i + 1] - t[i] for i in range(len(t) - 1)]
    stats = {
        "source_file": str(path),
        "raw_rows": raw_count,
        "cleaned_rows": len(cleaned),
        "duplicates_removed": raw_count - len(cleaned),
        "duration_s": round(t[-1] - t[0], 6),
        "median_dt_s": round(percentile(dts, 0.5), 6),
        "effective_rate_hz": round(1.0 / percentile(dts, 0.5), 2),
        "x_range_mm": round(max(x) - min(x), 3),
    }
    return cleaned, stats


def load_and_clean_force(
    path: Path, baseline_window_s: float = 0.5
) -> tuple[list[dict[str, float]], dict]:
    raw_count = 0
    cleaned: list[dict[str, float]] = []
    prev_vals = None
    with path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for r in reader:
            raw_count += 1
            vals = (r["ch1"], r["ch2"], r["ch3"], r["ch4"], r["ch5"], r["ch6"])
            if vals != prev_vals:
                cleaned.append(
                    {
                        "host_time_sec": float(r["host_time_sec"]),
                        "ch1": float(r["ch1"]),
                        "ch2": float(r["ch2"]),
                        "ch3": float(r["ch3"]),
                        "ch4": float(r["ch4"]),
                        "ch5": float(r["ch5"]),
                        "ch6": float(r["ch6"]),
                    }
                )
                prev_vals = vals

    base_rows = [r for r in cleaned if r["host_time_sec"] <= baseline_window_s]
    if not base_rows:
        base_rows = cleaned[:5]
    baseline = {
        f"ch{k}": sum(r[f"ch{k}"] for r in base_rows) / len(base_rows)
        for k in range(1, 7)
    }

    for r in cleaned:
        for k in range(1, 7):
            r[f"d_ch{k}"] = r[f"ch{k}"] - baseline[f"ch{k}"]
        r["force_dev_mag"] = math.sqrt(
            r["d_ch1"] ** 2 + r["d_ch2"] ** 2 + r["d_ch3"] ** 2
        )
        r["torque_dev_mag"] = math.sqrt(
            r["d_ch4"] ** 2 + r["d_ch5"] ** 2 + r["d_ch6"] ** 2
        )

    t = [r["host_time_sec"] for r in cleaned]
    dts = [t[i + 1] - t[i] for i in range(len(t) - 1)]
    stats = {
        "source_file": str(path),
        "raw_rows": raw_count,
        "cleaned_rows": len(cleaned),
        "stale_rows_removed": raw_count - len(cleaned),
        "compression_ratio": round(raw_count / len(cleaned), 1),
        "duration_s": round(t[-1] - t[0], 6),
        "median_dt_s": round(percentile(dts, 0.5), 6),
        "effective_rate_hz": round(1.0 / percentile(dts, 0.5), 2),
        "baseline_window_s": baseline_window_s,
        "resting_baseline": {k: round(v, 6) for k, v in baseline.items()},
    }
    return cleaned, stats


# ---------------------------------------------------------------------------
# Plotting: Simple 3-Panel Layout (Position, Filtered Force, Filtered Torque)
# ---------------------------------------------------------------------------

def render_svg_plot(
    out_svg: Path,
    t_sync: list[float],
    x_mm: list[float],
    d_chs_filt: list[list[float]],
    lag_used_s: float,
    cutoff_hz: float,
    trial: str | int,
) -> None:
    W, H = 1200, 880
    ml, mr = 90, 40
    pw = W - ml - mr
    panel_h = 215
    gap = 58
    tops = [72, 72 + (panel_h + gap), 72 + 2 * (panel_h + gap)]
    t_min, t_max = t_sync[0], t_sync[-1]

    f_lim = nice_sym_limit(d_chs_filt[:3], 0.01)
    t_lim = nice_sym_limit(d_chs_filt[3:], 0.0005)

    def sx(val: float) -> float:
        return ml + (val - t_min) / (t_max - t_min) * pw if t_max > t_min else ml

    def sy(val: float, ymin: float, ymax: float, top: float) -> float:
        return top + panel_h - (val - ymin) / (ymax - ymin) * panel_h if ymax > ymin else top + panel_h / 2

    def polyline(ys: list[float], ymin: float, ymax: float, top: float) -> str:
        return " ".join(f"{sx(t):.2f},{sy(y, ymin, ymax, top):.2f}" for t, y in zip(t_sync, ys))

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
        "<style>",
        "  text { font-family: 'Segoe UI', Arial, sans-serif; fill: #1f2937; }",
        "  .title { font-size: 18px; font-weight: 700; }",
        "  .subtitle { font-size: 12px; fill: #4b5563; }",
        "  .ptitle { font-size: 13.5px; font-weight: 700; }",
        "  .axis { font-size: 11px; fill: #374151; }",
        "  .tick { font-size: 10px; fill: #6b7280; }",
        "  .legend { font-size: 11px; }",
        "  .grid { stroke: #e5e7eb; stroke-width: 1; }",
        "  .zero { stroke: #9ca3af; stroke-width: 1; stroke-dasharray: 4,4; }",
        "  .frame { fill: #ffffff; stroke: #d1d5db; stroke-width: 1; }",
        "</style>",
        f'<rect width="{W}" height="{H}" fill="#f9fafb"/>',
        f'<text x="{ml}" y="30" class="title">UR10e End-Effector Position &amp; 6-Axis Force/Torque (Trial {trial})</text>',
        f'<text x="{ml}" y="49" class="subtitle">Synchronized at 50 Hz (lag = {lag_used_s:+.3f} s) | Zero-phase Butterworth low-pass filter ({cutoff_hz:g} Hz cutoff)</text>',
    ]

    def draw_panel_box(top: float, title: str, ymin: float, ymax: float, yticks: list[float], ylabel: str) -> None:
        lines.append(f'<text x="{ml}" y="{top-8}" class="ptitle">{title}</text>')
        lines.append(f'<rect x="{ml}" y="{top}" width="{pw}" height="{panel_h}" class="frame"/>')
        for sec in range(0, int(math.floor(t_max)) + 1):
            gx = sx(float(sec))
            lines.append(f'<line x1="{gx:.1f}" y1="{top}" x2="{gx:.1f}" y2="{top+panel_h}" class="grid"/>')
            lines.append(f'<text x="{gx:.1f}" y="{top+panel_h+15}" text-anchor="middle" class="tick">{sec}s</text>')
        for yt in yticks:
            gy = sy(yt, ymin, ymax, top)
            cls = "zero" if abs(yt) < 1e-12 else "grid"
            lines.append(f'<line x1="{ml}" y1="{gy:.1f}" x2="{ml+pw}" y2="{gy:.1f}" class="{cls}"/>')
            lines.append(f'<text x="{ml-8}" y="{gy+3.5:.1f}" text-anchor="end" class="tick">{yt:g}</text>')
        lines.append(
            f'<text x="{ml-62}" y="{top+panel_h/2:.1f}" text-anchor="middle" class="axis" '
            f'transform="rotate(-90 {ml-62} {top+panel_h/2:.1f})">{ylabel}</text>'
        )

    # Panel 1: X Position (auto-scaled Y range)
    x_min_val, x_max_val = min(x_mm), max(x_mm)
    x_pad = max(20.0, 0.08 * (x_max_val - x_min_val))
    y1_lo = math.floor((x_min_val - x_pad) / 50.0) * 50.0
    y1_hi = math.ceil((x_max_val + x_pad) / 50.0) * 50.0
    y1_step = (y1_hi - y1_lo) / 4.0
    y1_ticks = [round(y1_lo + i * y1_step, 1) for i in range(5)]
    draw_panel_box(tops[0], "1. End-Effector Position (X Axis)", y1_lo, y1_hi, y1_ticks, "X Position [mm]")
    lines.append(f'<polyline fill="none" stroke="#1d4ed8" stroke-width="2.2" points="{polyline(x_mm, y1_lo, y1_hi, tops[0])}"/>')
    lines.append(f'<line x1="{ml+14}" y1="{tops[0]+panel_h-18}" x2="{ml+36}" y2="{tops[0]+panel_h-18}" stroke="#1d4ed8" stroke-width="2.2"/>')
    lines.append(f'<text x="{ml+42}" y="{tops[0]+panel_h-14}" class="legend">X position [mm]</text>')

    # Panel 2: Filtered Force
    f_ticks = [-f_lim, -0.5 * f_lim, 0.0, 0.5 * f_lim, f_lim]
    draw_panel_box(tops[1], f"2. 6-Axis Force Sensor (Tare-Subtracted, Low-Pass {cutoff_hz:g} Hz)", -f_lim, f_lim, f_ticks, "ΔForce (ch1–ch3)")
    for k, (lbl, col) in enumerate([("Δch1", "#2563eb"), ("Δch2", "#16a34a"), ("Δch3", "#ea580c")]):
        lines.append(f'<polyline fill="none" stroke="{col}" stroke-width="2.0" points="{polyline(d_chs_filt[k], -f_lim, f_lim, tops[1])}"/>')
        lx = ml + 14 + k * 90
        lines.append(f'<line x1="{lx}" y1="{tops[1]+16}" x2="{lx+22}" y2="{tops[1]+16}" stroke="{col}" stroke-width="2.0"/>')
        lines.append(f'<text x="{lx+28}" y="{tops[1]+20}" class="legend">{lbl}</text>')

    # Panel 3: Filtered Torque
    t_ticks = [-t_lim, -0.5 * t_lim, 0.0, 0.5 * t_lim, t_lim]
    draw_panel_box(tops[2], f"3. 6-Axis Torque Sensor (Tare-Subtracted, Low-Pass {cutoff_hz:g} Hz)", -t_lim, t_lim, t_ticks, "ΔTorque (ch4–ch6)")
    for k, (lbl, col) in enumerate([("Δch4", "#7c3aed"), ("Δch5", "#db2777"), ("Δch6", "#0891b2")]):
        lines.append(f'<polyline fill="none" stroke="{col}" stroke-width="2.0" points="{polyline(d_chs_filt[k+3], -t_lim, t_lim, tops[2])}"/>')
        lx = ml + 14 + k * 90
        lines.append(f'<line x1="{lx}" y1="{tops[2]+16}" x2="{lx+22}" y2="{tops[2]+16}" stroke="{col}" stroke-width="2.0"/>')
        lines.append(f'<text x="{lx+28}" y="{tops[2]+20}" class="legend">{lbl}</text>')
    lines.append(f'<text x="{ml+pw/2:.1f}" y="{tops[2]+panel_h+34}" text-anchor="middle" class="axis">Time [s]</text>')

    lines.append("</svg>")
    out_svg.write_text("\n".join(lines), encoding="utf-8")


def render_matplotlib_png(
    out_png: Path,
    t_sync: list[float],
    x_mm: list[float],
    d_chs_filt: list[list[float]],
    lag_used_s: float,
    cutoff_hz: float,
    trial: str | int,
    no_show: bool = False,
) -> bool:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return False

    fig, axes = plt.subplots(3, 1, figsize=(12, 9.2), sharex=True)
    t_min, t_max = t_sync[0], t_sync[-1]
    f_lim = nice_sym_limit(d_chs_filt[:3], 0.01)
    t_lim = nice_sym_limit(d_chs_filt[3:], 0.0005)

    # Panel 1: X Position
    axes[0].plot(t_sync, x_mm, lw=2.0, color="#1d4ed8", label="X position [mm]")
    axes[0].set_ylabel("X Position [mm]")
    axes[0].set_xlim(t_min, t_max)
    axes[0].set_title(f"1. UR10e End-Effector Position (Trial {trial}, lag={lag_used_s:+.3f} s)", pad=20, fontweight="bold")
    axes[0].legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=8.5, frameon=False)
    axes[0].grid(True, alpha=0.25)

    # Panel 2: Filtered Force
    for k, (lbl, col) in enumerate([("Δch1", "#2563eb"), ("Δch2", "#16a34a"), ("Δch3", "#ea580c")]):
        axes[1].plot(t_sync, d_chs_filt[k], lw=1.8, color=col, label=lbl)
    axes[1].axhline(0.0, color="#9ca3af", ls="--", lw=0.8)
    axes[1].set_ylim(-f_lim, f_lim)
    axes[1].set_ylabel("ΔForce (ch1–ch3)")
    axes[1].set_title(f"2. 6-Axis Force Sensor (Tare-Subtracted, Low-Pass {cutoff_hz:g} Hz)", pad=20, fontweight="bold")
    axes[1].legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=8.5, ncol=3, frameon=False)
    axes[1].grid(True, alpha=0.25)

    # Panel 3: Filtered Torque
    for k, (lbl, col) in enumerate([("Δch4", "#7c3aed"), ("Δch5", "#db2777"), ("Δch6", "#0891b2")]):
        axes[2].plot(t_sync, d_chs_filt[k + 3], lw=1.8, color=col, label=lbl)
    axes[2].axhline(0.0, color="#9ca3af", ls="--", lw=0.8)
    axes[2].set_ylim(-t_lim, t_lim)
    axes[2].set_ylabel("ΔTorque (ch4–ch6)")
    axes[2].set_xlabel("Time [s]")
    axes[2].set_title(f"3. 6-Axis Torque Sensor (Tare-Subtracted, Low-Pass {cutoff_hz:g} Hz)", pad=20, fontweight="bold")
    axes[2].legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=8.5, ncol=3, frameon=False)
    axes[2].grid(True, alpha=0.25)

    fig.tight_layout(h_pad=1.4)
    fig.savefig(out_png, dpi=150, bbox_inches="tight")

    backend = plt.get_backend().lower()
    is_interactive = backend not in ("agg", "cairo", "pdf", "ps", "svg", "template")
    if not no_show and is_interactive:
        plt.show()
    plt.close(fig)
    return True


def render_dotnet_png(
    out_png: Path,
    t_sync: list[float],
    x_mm: list[float],
    d_chs_filt: list[list[float]],
    lag_used_s: float,
    cutoff_hz: float,
    trial: str | int,
) -> bool:
    """Fallback PNG renderer on Windows using .NET System.Drawing when matplotlib is unavailable."""
    if os.name != "nt":
        return False

    f_lim = nice_sym_limit(d_chs_filt[:3], 0.01)
    t_lim = nice_sym_limit(d_chs_filt[3:], 0.0005)
    payload = {
        "out_png": str(out_png.resolve()),
        "trial": trial,
        "lag_s": lag_used_s,
        "cutoff_hz": cutoff_hz,
        "t": t_sync,
        "x": x_mm,
        "d_chs": d_chs_filt,
        "f_lim": f_lim,
        "t_lim": t_lim,
    }

    ps_script = r"""
param([string]$JsonPath)
Add-Type -AssemblyName System.Drawing
$data = Get-Content -Raw -Path $JsonPath | ConvertFrom-Json

$W = 1560; $H = 1120
$ml = 115; $mr = 55; $pw = $W - $ml - $mr
$ph = 265; $gap = 78
$tops = @(96, (96 + $ph + $gap), (96 + 2*($ph + $gap)))

$bmp = New-Object System.Drawing.Bitmap($W, $H)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
$g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
$g.Clear([System.Drawing.Color]::FromArgb(249, 250, 251))

$fTitle  = New-Object System.Drawing.Font("Segoe UI", 16, [System.Drawing.FontStyle]::Bold)
$fSub    = New-Object System.Drawing.Font("Segoe UI", 10.5)
$fPTitle = New-Object System.Drawing.Font("Segoe UI", 12, [System.Drawing.FontStyle]::Bold)
$fAxis   = New-Object System.Drawing.Font("Segoe UI", 10)
$fTick   = New-Object System.Drawing.Font("Segoe UI", 9.5)
$fLeg    = New-Object System.Drawing.Font("Segoe UI", 10)

$bDark  = [System.Drawing.Brushes]::Black
$bMuted = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(75, 85, 99))
$bWhite = [System.Drawing.Brushes]::White
$pFrame = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(209, 213, 219), 1.2)
$pGrid  = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(229, 231, 235), 1.0)
$pZero  = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(156, 163, 175), 1.2)
$pZero.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dash

$g.DrawString("UR10e End-Effector Position & 6-Axis Force/Torque (Trial $($data.trial))", $fTitle, $bDark, $ml, 18)
$g.DrawString("Synchronized at 50 Hz (lag = $([string]::Format('{0:+0.000;-0.000;+0.000}', $data.lag_s)) s)  |  Zero-phase Butterworth low-pass filter ($($data.cutoff_hz) Hz cutoff)", $fSub, $bMuted, $ml, 48)

$tMin = [double]$data.t[0]
$tMax = [double]$data.t[$data.t.Count - 1]

function MapX([double]$v) { return [float]($ml + ($v - $tMin) / ($tMax - $tMin) * $pw) }
function MapY([double]$v, [double]$ymin, [double]$ymax, [float]$top) {
    return [float]($top + $ph - ($v - $ymin) / ($ymax - $ymin) * $ph)
}
function DrawCurve($ys, [double]$ymin, [double]$ymax, [float]$top, $pen) {
    $pts = New-Object 'System.Drawing.PointF[]' $data.t.Count
    for ($i = 0; $i -lt $data.t.Count; $i++) {
        $pts[$i] = New-Object System.Drawing.PointF((MapX $data.t[$i]), (MapY $ys[$i] $ymin $ymax $top))
    }
    $g.DrawLines($pen, $pts)
}
function DrawVText([string]$txt, [float]$x, [float]$y, $font, $brush) {
    $state = $g.Save()
    $g.TranslateTransform($x, $y)
    $g.RotateTransform(-90)
    $sz = $g.MeasureString($txt, $font)
    $g.DrawString($txt, $font, $brush, -$sz.Width/2, -$sz.Height/2)
    $g.Restore($state)
}
function DrawPanel([float]$top, [string]$title, [double]$ymin, [double]$ymax, $yticks, [string]$ylabel) {
    $g.DrawString($title, $fPTitle, $bDark, $ml, $top - 26)
    $g.FillRectangle($bWhite, $ml, $top, $pw, $ph)
    for ($s = 0; $s -le [Math]::Floor($tMax); $s++) {
        $gx = MapX ([double]$s)
        $g.DrawLine($pGrid, $gx, $top, $gx, $top + $ph)
        $lbl = "${s}s"
        $sz = $g.MeasureString($lbl, $fTick)
        $g.DrawString($lbl, $fTick, $bMuted, $gx - $sz.Width/2, $top + $ph + 5)
    }
    foreach ($yt in $yticks) {
        $gy = MapY ([double]$yt) $ymin $ymax $top
        $pen = if ([Math]::Abs([double]$yt) -lt 1e-12) { $pZero } else { $pGrid }
        $g.DrawLine($pen, $ml, $gy, $ml + $pw, $gy)
        $lbl = [string]([Math]::Round([double]$yt, 6))
        $sz = $g.MeasureString($lbl, $fTick)
        $g.DrawString($lbl, $fTick, $bMuted, $ml - $sz.Width - 8, $gy - $sz.Height/2)
    }
    $g.DrawRectangle($pFrame, $ml, $top, $pw, $ph)
    DrawVText $ylabel ($ml - 80) ($top + $ph/2) $fAxis $bMuted
}

# Panel 1: X Position
DrawPanel $tops[0] "1. End-Effector Position (X Axis)" -800 -200 @(-800,-650,-500,-350,-200) "X Position [mm]"
$pBlue = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(29, 78, 216), 2.8)
DrawCurve $data.x -800 -200 $tops[0] $pBlue
$g.DrawLine($pBlue, $ml+18, $tops[0]+$ph-22, $ml+48, $tops[0]+$ph-22)
$g.DrawString("X position [mm]", $fLeg, $bDark, $ml+54, $tops[0]+$ph-31)

# Panel 2: Filtered Force
$fl = [double]$data.f_lim
$nfl = -$fl
$fTicks = @($nfl, (-0.5 * $fl), 0.0, (0.5 * $fl), $fl)
DrawPanel $tops[1] "2. 6-Axis Force Sensor (Tare-Subtracted, Low-Pass $($data.cutoff_hz) Hz)" $nfl $fl $fTicks "dForce (ch1-ch3)"
$fCols = @(
    [System.Drawing.Color]::FromArgb(37, 99, 235),
    [System.Drawing.Color]::FromArgb(22, 163, 74),
    [System.Drawing.Color]::FromArgb(234, 88, 12)
)
$fLbls = @("d_ch1", "d_ch2", "d_ch3")
for ($k = 0; $k -lt 3; $k++) {
    $pen = New-Object System.Drawing.Pen($fCols[$k], 2.4)
    DrawCurve $data.d_chs[$k] $nfl $fl $tops[1] $pen
    $lx = $ml + 18 + $k * 115
    $g.DrawLine($pen, $lx, $tops[1]+18, $lx+28, $tops[1]+18)
    $g.DrawString($fLbls[$k], $fLeg, $bDark, $lx+34, $tops[1]+9)
    $pen.Dispose()
}

# Panel 3: Filtered Torque
$tl = [double]$data.t_lim
$ntl = -$tl
$tTicks = @($ntl, (-0.5 * $tl), 0.0, (0.5 * $tl), $tl)
DrawPanel $tops[2] "3. 6-Axis Torque Sensor (Tare-Subtracted, Low-Pass $($data.cutoff_hz) Hz)" $ntl $tl $tTicks "dTorque (ch4-ch6)"
$tCols = @(
    [System.Drawing.Color]::FromArgb(124, 58, 237),
    [System.Drawing.Color]::FromArgb(219, 39, 119),
    [System.Drawing.Color]::FromArgb(8, 145, 178)
)
$tLbls = @("d_ch4", "d_ch5", "d_ch6")
for ($k = 0; $k -lt 3; $k++) {
    $pen = New-Object System.Drawing.Pen($tCols[$k], 2.4)
    DrawCurve $data.d_chs[$k+3] $ntl $tl $tops[2] $pen
    $lx = $ml + 18 + $k * 115
    $g.DrawLine($pen, $lx, $tops[2]+18, $lx+28, $tops[2]+18)
    $g.DrawString($tLbls[$k], $fLeg, $bDark, $lx+34, $tops[2]+9)
    $pen.Dispose()
}
$szX = $g.MeasureString("Time [s]", $fAxis)
$g.DrawString("Time [s]", $fAxis, $bDark, $ml + $pw/2 - $szX.Width/2, $tops[2] + $ph + 26)

$bmp.Save($data.out_png, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
"""

    with tempfile.TemporaryDirectory() as tmpdir:
        json_path = Path(tmpdir) / "plot_data.json"
        ps_path = Path(tmpdir) / "render_plot.ps1"
        json_path.write_text(json.dumps(payload), encoding="utf-8")
        ps_path.write_text(ps_script, encoding="utf-8")
        res = subprocess.run(
            ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(ps_path), "-JsonPath", str(json_path)],
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            print(f"Warning: PNG fallback failed: {res.stderr.strip()}")
            return False
    return out_png.exists()


# ---------------------------------------------------------------------------
# Main Pipeline
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(description="Clean, filter, correlate, plot, and sync EE pose + 6-axis force data.")
    parser.add_argument(
        "--trial-dir",
        type=Path,
        default=None,
        help="Per-trial recording directory (e.g. recordings/20261127_161556); auto-discovers force/ and defaults output to synchronization/<trial_id>/",
    )
    parser.add_argument("--trial", type=str, default=None, help="Trial ID or timestamp_tag suffix (default: 0, or trial-dir name)")
    parser.add_argument("--input-dir", type=Path, default=None)
    parser.add_argument("--output-dir", type=Path, default=None)
    parser.add_argument("--rate-hz", type=float, default=50.0, help="Uniform synced grid rate in Hz (default: 50)")
    parser.add_argument(
        "--cutoff-hz",
        type=float,
        default=2.5,
        help="Zero-phase Butterworth low-pass filter cutoff in Hz for force/torque channels (default: 2.5)",
    )
    parser.add_argument(
        "--lag",
        type=float,
        default=0.0,
        help="Time offset lag_s applied as t_pose = t_force + lag_s (default: 0.0)",
    )
    parser.add_argument("--no-show", action="store_true", help="Save plot without opening interactive window")
    args = parser.parse_args()

    project_root = Path(__file__).resolve().parent.parent.parent
    if args.trial_dir is not None:
        t_dir = args.trial_dir if args.trial_dir.is_absolute() else (project_root / args.trial_dir)
        if not t_dir.exists():
            raise FileNotFoundError(f"Trial directory not found: {t_dir}")
        input_dir = args.input_dir or ((t_dir / "force") if (t_dir / "force").is_dir() else t_dir)
        output_dir = args.output_dir or (project_root / "synchronization" / t_dir.name)
        trial_id = args.trial or t_dir.name
        pose_cands = sorted(input_dir.glob("ee_pose*processed*.csv"))
        force_cands = sorted(input_dir.glob("gsv_six_axis*processed*.csv"))
        if not pose_cands or not force_cands:
            raise FileNotFoundError(f"Missing processed EE pose or GSV force CSV in {input_dir}")
        pose_path = pose_cands[-1]
        force_path = force_cands[-1]
    else:
        trial_id = args.trial or "0"
        input_dir = args.input_dir or Path("recordings/force_recordings")
        output_dir = args.output_dir or Path("synchronization/synced_ee_force")
        pose_candidates = [
            input_dir / f"ee_pose_log_processed_{trial_id}.csv",
            input_dir / f"ee_pose_processed_{trial_id}.csv",
        ]
        pose_path = next((p for p in pose_candidates if p.exists()), pose_candidates[0])
        force_path = input_dir / f"gsv_six_axis_processed_{trial_id}.csv"

    args.trial = trial_id
    args.input_dir = input_dir
    args.output_dir = output_dir
    args.output_dir.mkdir(parents=True, exist_ok=True)

    # 1. Clean both datasets
    pose_clean, pose_stats = load_and_clean_pose(pose_path)
    force_clean, force_stats = load_and_clean_force(force_path)

    pose_clean_path = args.output_dir / f"ee_pose_cleaned_{args.trial}.csv"
    with pose_clean_path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(pose_clean[0].keys()))
        w.writeheader()
        w.writerows(pose_clean)

    force_clean_path = args.output_dir / f"gsv_six_axis_cleaned_{args.trial}.csv"
    with force_clean_path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(force_clean[0].keys()))
        w.writeheader()
        w.writerows(force_clean)

    # 2. Synchronize onto uniform grid (t_pose = t_force + args.lag)
    t_p = [r["stamp_sec"] for r in pose_clean]
    t_f = [r["host_time_sec"] for r in force_clean]
    t_f_shifted = [tf + args.lag for tf in t_f]
    t_start = max(t_p[0], t_f_shifted[0])
    t_end = min(t_p[-1], t_f_shifted[-1])
    dt_sync = 1.0 / args.rate_hz
    n_sync = int(math.floor((t_end - t_start) / dt_sync)) + 1
    t_sync = [round(t_start + i * dt_sync, 6) for i in range(n_sync)]

    x_s = linear_interp(t_p, [r["x_mm"] for r in pose_clean], t_sync)
    y_s = linear_interp(t_p, [r["y_mm"] for r in pose_clean], t_sync)
    z_s = linear_interp(t_p, [r["z_mm"] for r in pose_clean], t_sync)
    qx_s = linear_interp(t_p, [r["qx"] for r in pose_clean], t_sync)
    qy_s = linear_interp(t_p, [r["qy"] for r in pose_clean], t_sync)
    qz_s = linear_interp(t_p, [r["qz"] for r in pose_clean], t_sync)
    qw_s = linear_interp(t_p, [r["qw"] for r in pose_clean], t_sync)

    ch_s = [linear_interp(t_f_shifted, [r[f"ch{k}"] for r in force_clean], t_sync) for k in range(1, 7)]
    dch_s = [linear_interp(t_f_shifted, [r[f"d_ch{k}"] for r in force_clean], t_sync) for k in range(1, 7)]
    dch_filt = [butter_lowpass_zero_phase(dch_s[k], args.rate_hz, args.cutoff_hz) for k in range(6)]
    fmag_filt = [math.sqrt(dch_filt[0][i] ** 2 + dch_filt[1][i] ** 2 + dch_filt[2][i] ** 2) for i in range(n_sync)]
    tmag_filt = [math.sqrt(dch_filt[3][i] ** 2 + dch_filt[4][i] ** 2 + dch_filt[5][i] ** 2) for i in range(n_sync)]

    synced_path = args.output_dir / f"ee_force_synced_{args.trial}.csv"
    synced_fields = [
        "time_s", "x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw",
        "ch1", "ch2", "ch3", "ch4", "ch5", "ch6",
        "d_ch1", "d_ch2", "d_ch3", "d_ch4", "d_ch5", "d_ch6",
        "d_ch1_filt", "d_ch2_filt", "d_ch3_filt", "d_ch4_filt", "d_ch5_filt", "d_ch6_filt",
        "force_dev_mag_filt", "torque_dev_mag_filt",
    ]
    with synced_path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(synced_fields)
        for i in range(n_sync):
            w.writerow([
                f"{t_sync[i]:.6f}",
                f"{x_s[i]:.4f}", f"{y_s[i]:.4f}", f"{z_s[i]:.4f}",
                f"{qx_s[i]:.7f}", f"{qy_s[i]:.7f}", f"{qz_s[i]:.7f}", f"{qw_s[i]:.7f}",
                *(f"{ch_s[k][i]:.7f}" for k in range(6)),
                *(f"{dch_s[k][i]:.7f}" for k in range(6)),
                *(f"{dch_filt[k][i]:.7f}" for k in range(6)),
                f"{fmag_filt[i]:.7f}", f"{tmag_filt[i]:.7f}",
            ])

    # 3. Correlation summary (stored in JSON)
    zero_lag_corr = {
        f"ch{k+1}": round(pearson_r(x_s, dch_filt[k]), 4) for k in range(6)
    }

    # 4. Plot simple 3-panel SVG + PNG (copied to image/)
    svg_path = args.output_dir / f"ee_force_analysis_{args.trial}.svg"
    render_svg_plot(svg_path, t_sync, x_s, dch_filt, args.lag, args.cutoff_hz, args.trial)

    png_name = (
        f"ee_force_{args.trial}_sync.png"
        if str(args.trial).lower().startswith("trial")
        else f"ee_force_trial{args.trial}_sync.png"
    )
    png_path = args.output_dir / png_name
    png_ok = render_matplotlib_png(
        png_path, t_sync, x_s, dch_filt, args.lag, args.cutoff_hz, args.trial, no_show=args.no_show
    )
    if not png_ok:
        png_ok = render_dotnet_png(png_path, t_sync, x_s, dch_filt, args.lag, args.cutoff_hz, args.trial)

    img_copy_path = None
    if png_ok:
        img_root = (project_root / "Image") if (project_root / "Image").exists() else (project_root / "image")
        img_dir = img_root / "ee_force"
        img_dir.mkdir(parents=True, exist_ok=True)
        img_copy_path = img_dir / png_name
        shutil.copy2(png_path, img_copy_path)

    # 5. Save JSON summary
    summary = {
        "trial": args.trial,
        "pose_cleaning": pose_stats,
        "force_cleaning": force_stats,
        "filter": {
            "type": "zero-phase 2nd-order Butterworth low-pass (forward-backward)",
            "cutoff_hz": args.cutoff_hz,
            "sample_rate_hz": args.rate_hz,
        },
        "sync": {
            "rate_hz": args.rate_hz,
            "applied_lag_s": args.lag,
            "overlap_start_s": t_start,
            "overlap_end_s": t_end,
            "synced_rows": n_sync,
        },
        "zero_lag_pearson_r_x_vs_filtered_ch": zero_lag_corr,
        "outputs": {
            "pose_cleaned_csv": str(pose_clean_path),
            "force_cleaned_csv": str(force_clean_path),
            "synced_csv": str(synced_path),
            "plot_svg": str(svg_path),
            "plot_png": str(png_path) if png_ok else None,
            "plot_png_image_copy": str(img_copy_path) if img_copy_path else None,
        },
    }
    summary_path = args.output_dir / f"ee_force_sync_summary_{args.trial}.json"
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    print(f"Saved cleaned pose:   {pose_clean_path} ({pose_stats['raw_rows']} -> {pose_stats['cleaned_rows']} rows)")
    print(f"Saved cleaned force:  {force_clean_path} ({force_stats['raw_rows']:,} -> {force_stats['cleaned_rows']} rows)")
    print(f"Saved synced CSV:     {synced_path} ({n_sync} rows @ {args.rate_hz:.0f} Hz, cutoff={args.cutoff_hz:g} Hz)")
    print(f"Saved SVG plot:       {svg_path}")
    if png_ok:
        print(f"Saved PNG plot:       {png_path} (and {img_copy_path})")
    print(f"Saved JSON summary:   {summary_path}")


if __name__ == "__main__":
    main()

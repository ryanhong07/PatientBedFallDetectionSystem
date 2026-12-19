#!/usr/bin/env python3
"""
One-page comparison of the six test setups (about 10 trials each).

Reads  new_graphs/head_neck_metrics.csv  (written by make_head_neck_graphs.py) and
       new_graphs/trial_setups.csv      (setup of every trial, transcribed from TrialsNotes.pdf)
Writes new_graphs/setup_summary.png

Usage (from the project root):
    python new_graphs/make_setup_summary.py

Every metric here comes from the dummy alone (no radar/dummy synchronisation involved).
"""

from __future__ import annotations

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

HERE = Path(__file__).resolve().parent
METRICS = HERE / "head_neck_metrics.csv"
SETUPS = HERE / "trial_setups.csv"
OUT = HERE / "setup_summary.png"

ORDER = ["S1", "S2", "S3", "S4", "S5", "S6"]          # grouped by sheet: (40 cm, 50 cm) per sheet
C_BED = {40.3: "#257de0", 50.0: "#f47230"}            # validated categorical slots 1 and 2
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
HIC_LIMIT, NIJ_LIMIT = 700.0, 1.0                     # FMVSS 208, Hybrid III 50th male


def num(s):
    """CSV cell -> float, or None for an empty cell (value not reported)."""
    return float(s) if s not in (None, "") else None


def load():
    m = {int(r["trial"]): r for r in csv.DictReader(open(METRICS, encoding="utf-8"))}
    s = {int(r["trial"]): r for r in csv.DictReader(open(SETUPS, encoding="utf-8"))}
    trials = []
    for n, st in sorted(s.items()):
        if st["valid"] != "1" or n not in m:
            continue
        r = m[n]
        measured = r["omega_source"].startswith("measured")
        a = num(r["peak_head_alpha_rad_s2"])
        trials.append(dict(
            n=n, setup=st["setup"], bed=float(st["bed_height_cm"]), sheet=st["sheet"], push=st["push"],
            feet=st["feet"], trigger=st["trigger"], fall=r["fall"] == "1",
            peak_g=float(r["peak_head_acc_g"]), hic=float(r["hic15"]), nij=float(r["nij"]),
            un=float(r["peak_upper_neck_F_N"]) / 1e3, ln=float(r["peak_lower_neck_F_N"]) / 1e3,
            w_pre=num(r.get("peak_head_omega_pre_impact_rad_s")),
            a_meas=a / 1e3 if (measured and a is not None) else None,   # α only where a gyro measured it
            w_measured=measured))
    return trials


def setup_info(trials):
    info = {}
    for S in ORDER:
        ts = [t for t in trials if t["setup"] == S]
        nums = [t["n"] for t in ts]
        info[S] = dict(trials=ts, bed=ts[0]["bed"], sheet=ts[0]["sheet"], push=ts[0]["push"],
                       feet=ts[0]["feet"], trig=sorted({t["trigger"] for t in ts}),
                       span=f"{min(nums)}–{max(nums)}", n=len(ts), falls=sum(t["fall"] for t in ts))
    return info


def xpos():
    """Setups in sheet pairs, with a gap between the pairs."""
    return {S: i + 0.6 * (i // 2) for i, S in enumerate(ORDER)}


def style_axis(ax, title, ylabel):
    ax.set_title(title, loc="left", fontsize=10.5, fontweight="bold", color=TEXT, pad=6)
    ax.set_ylabel(ylabel, fontsize=8.5, color=TEXT2)
    ax.grid(True, axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color("#bbbbbb")
    ax.tick_params(colors=TEXT2, labelsize=8)


def x_ticks(ax, info, X):
    ax.set_xticks([X[S] for S in ORDER])
    ax.set_xticklabels([f"{S}\n{info[S]['bed']:g} cm" for S in ORDER], fontsize=7.5, color=TEXT2)
    ax.set_xlim(-0.6, X["S6"] + 0.6)
    # sheet name under each pair
    for k, sheet in enumerate(["bed sheet", "single-use", "reusable"]):
        xc = (X[ORDER[2 * k]] + X[ORDER[2 * k + 1]]) / 2
        ax.annotate(sheet, (xc, 0), xycoords=("data", "axes fraction"), xytext=(0, -27),
                    textcoords="offset points", ha="center", va="top", fontsize=7.5, color=TEXT, style="italic")


def strip(ax, info, X, key, title, ylabel, log=False, limit=None, limit_lbl=None, falls_only_median=True,
          marker_by=None):
    rng = np.random.default_rng(7)
    for S in ORDER:
        ts = info[S]["trials"]
        c = C_BED[info[S]["bed"]]
        jit = (rng.random(len(ts)) - 0.5) * 0.42
        for t, j in zip(ts, jit):
            v = t[key]
            if v is None:                                 # not reported for this trial
                continue
            if log:
                v = max(v, 0.3)
            mk = "^" if (marker_by and not t[marker_by]) else "o"
            if t["fall"]:
                ax.scatter(X[S] + j, v, s=34, marker=mk, color=c, edgecolor="white", linewidth=1.0, zorder=3)
            else:
                ax.scatter(X[S] + j, v, s=30, marker=mk, facecolor="none", edgecolor="#9a9a9a", linewidth=1.1, zorder=2)
        vals = [t[key] for t in ts if t[key] is not None and (t["fall"] or not falls_only_median)]
        if vals:
            med = float(np.median(vals))
            ax.plot([X[S] - 0.3, X[S] + 0.3], [med, med], color=TEXT, lw=2.0, solid_capstyle="round", zorder=4)
    if log:
        ax.set_yscale("log")
    if limit is not None:
        ax.axhline(limit, color="#ec4647", lw=1.2, ls="--", zorder=1)
        ax.annotate(limit_lbl, (1.0, limit), xycoords=("axes fraction", "data"), xytext=(-2, 3),
                    textcoords="offset points", ha="right", va="bottom", fontsize=7, color="#b8282a")
    style_axis(ax, title, ylabel)
    x_ticks(ax, info, X)


def fall_rate(ax, info, X):
    for S in ORDER:
        rate = 100.0 * info[S]["falls"] / info[S]["n"]
        ax.bar(X[S], rate, width=0.62, color=C_BED[info[S]["bed"]], zorder=3)
        ax.text(X[S], rate + 2.5, f"{info[S]['falls']}/{info[S]['n']}", ha="center", va="bottom",
                fontsize=8.5, color=TEXT, fontweight="bold")
    ax.set_ylim(0, 115)
    ax.set_yticks([0, 25, 50, 75, 100])
    style_axis(ax, "a. Fall rate", "falls [% of trials]")
    x_ticks(ax, info, X)


def header_table(ax, info):
    ax.axis("off")
    rows = [
        ["Trials"] + [info[S]["span"] + (" (no 17)" if S == "S2" else "") for S in ORDER],
        ["Bed height"] + [f"{info[S]['bed']:g} cm" for S in ORDER],
        ["Sheet"] + [info[S]["sheet"] for S in ORDER],
        ["Push"] + [info[S]["push"] for S in ORDER],
        ["Feet"] + [info[S]["feet"] for S in ORDER],
        ["Trigger"] + ["/".join(info[S]["trig"]) for S in ORDER],
    ]
    tab = ax.table(cellText=rows, colLabels=["Setup"] + ORDER, loc="upper center", cellLoc="center",
                   colWidths=[0.1] + [0.15] * 6)
    tab.auto_set_font_size(False)
    tab.set_fontsize(8.5)
    tab.scale(1.0, 1.32)
    diff = set()                                          # no setup differs beyond height / sheet / feet
    for (r, c), cell in tab.get_celld().items():
        cell.set_edgecolor("#d0d0d0")
        if r == 0:
            cell.set_text_props(fontweight="bold", color="white")
            cell.set_facecolor(C_BED[info[ORDER[c - 1]]["bed"]] if c > 0 else "#555555")
        elif c == 0:
            cell.set_text_props(fontweight="bold", color=TEXT)
            cell.set_facecolor("#f3f3f3")
        if (r, c) in diff:
            cell.set_text_props(fontweight="bold", color="#b8282a")


def numbers_table(ax, info):
    ax.axis("off")
    def med_max(S, k, fmt):
        v = [t[k] for t in info[S]["trials"] if t["fall"]]
        return "–" if not v else f"{fmt.format(np.median(v))} ({fmt.format(max(v))})"
    rows = []
    for S in ORDER:
        f = [t for t in info[S]["trials"] if t["fall"]]
        over = [t["n"] for t in f if t["hic"] > HIC_LIMIT]
        rows.append([S, f"{info[S]['falls']}/{info[S]['n']}", med_max(S, "peak_g", "{:.0f}"), med_max(S, "hic", "{:.0f}"),
                     med_max(S, "nij", "{:.2f}"), med_max(S, "un", "{:.1f}"), med_max(S, "ln", "{:.1f}"),
                     ", ".join(f"T{n}" for n in over) or "–"])
    cols = ["Setup", "Falls", "Head |a| [g]", "HIC15", "Nij", "Upper neck [kN]", "Lower neck [kN]", "HIC15 > 700"]
    tab = ax.table(cellText=rows, colLabels=cols, loc="upper center", cellLoc="center",
                   colWidths=[0.07, 0.07, 0.14, 0.14, 0.13, 0.15, 0.15, 0.15])
    tab.auto_set_font_size(False)
    tab.set_fontsize(8.5)
    tab.scale(1.0, 1.4)
    for (r, c), cell in tab.get_celld().items():
        cell.set_edgecolor("#d0d0d0")
        if r == 0:
            cell.set_text_props(fontweight="bold", color=TEXT)
            cell.set_facecolor("#f0f0f0")
        elif c == 0:
            cell.set_text_props(fontweight="bold", color="white")
            cell.set_facecolor(C_BED[info[ORDER[r - 1]]["bed"]])
    ax.set_title("Key numbers — falls only: median (max)", loc="left", fontsize=10.5, fontweight="bold", color=TEXT)


def main():
    trials = load()
    info = setup_info(trials)
    X = xpos()

    fig = plt.figure(figsize=(17, 14.5))
    gs = fig.add_gridspec(4, 4, height_ratios=[0.40, 1, 1, 0.95], hspace=0.55, wspace=0.28,
                          left=0.05, right=0.985, top=0.93, bottom=0.03)

    header_table(fig.add_subplot(gs[0, :]), info)

    fall_rate(fig.add_subplot(gs[1, 0]), info, X)
    strip(fig.add_subplot(gs[1, 1]), info, X, "peak_g", "b. Peak head acceleration |a|", "g (log scale)", log=True)
    strip(fig.add_subplot(gs[1, 2]), info, X, "hic", "c. HIC15", "HIC15", limit=HIC_LIMIT,
          limit_lbl="FMVSS 208 limit 700")
    strip(fig.add_subplot(gs[1, 3]), info, X, "nij", "d. Nij (upper neck)", "Nij", limit=NIJ_LIMIT,
          limit_lbl="limit 1.0")
    strip(fig.add_subplot(gs[2, 0]), info, X, "un", "e. Peak upper neck force |F|", "kN")
    strip(fig.add_subplot(gs[2, 1]), info, X, "ln", "f. Peak lower neck force |F|", "kN")
    strip(fig.add_subplot(gs[2, 2]), info, X, "w_pre", "g. Peak head |ω| before first impact", "rad/s",
          marker_by="w_measured")
    strip(fig.add_subplot(gs[2, 3]), info, X, "a_meas", "h. Peak head |α| (gyro trials only)", "krad/s²")

    numbers_table(fig.add_subplot(gs[3, 1:3]), info)

    handles = [
        Line2D([], [], marker="o", ls="", color=C_BED[40.3], markeredgecolor="white", markersize=8, label="fall, bed 40.3 cm"),
        Line2D([], [], marker="o", ls="", color=C_BED[50.0], markeredgecolor="white", markersize=8, label="fall, bed 50 cm"),
        Line2D([], [], marker="o", ls="", markerfacecolor="none", markeredgecolor="#9a9a9a", markersize=8, label="no fall"),
        Line2D([], [], color=TEXT, lw=2.0, label="median of the falls"),
        Line2D([], [], marker="^", ls="", color="#9a9a9a", markeredgecolor="white", markersize=9,
               label="triangle (g only): ω estimated, no 3-axis gyro"),
    ]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 0.958), ncol=5, frameon=False,
               fontsize=9, labelcolor=TEXT)
    fig.suptitle("Fall trials by setup — bed height (with feet on / off the floor) × sheet  ·  one dot per trial", fontsize=16,
                 fontweight="bold", color=TEXT, y=0.985)
    fig.text(0.05, 0.004, "Fall = peak head resultant ≥ 7 g. Trial17 excluded (invalid). Crossed-out rows of TrialsNotes.pdf "
             "have no recordings.\ng: peak |ω| before first impact (head |a| > 3 g), falls only, estimated without a gyro "
             "(trials 11–44) and measured for 51–62; it is a median 50% of the true peak on gyro falls (range 12–69%). "
             "h: measured only (51–62). All metrics come from the dummy alone (no radar/dummy synchronisation).",
             fontsize=7.5, color=TEXT2)
    fig.savefig(OUT, dpi=130, facecolor="white")
    print(f"saved {OUT}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Head angular velocity for trials without a 3-axis gyro: regression + neck load cell fusion.

Validation of the fall-phase fusion used by make_head_neck_graphs.py (the fusion functions
live there; this script imports them).

Idea
----
Before the head touches anything, the only loads on the head are gravity (no moment about
the head's centre of mass) and the upper-neck load cell (EK6264N). So the head's angular
acceleration is a linear function of the measured neck moments and forces:

    alpha_gyro_frame  ~=  [Mx My Mz Fx Fy Fz] @ W          (W: 6 x 3)

W holds the head inertia, the load-cell-to-CG offset and the axis mapping between the load
cell and the gyro. It is fitted on gyro trials, fall phase only (start -> first impact).
Integrating it gives angular velocity with good high-frequency content but slow drift, so it
is fused with the existing ridge-regression estimate (make_head_neck_graphs.OmegaModel):

    omega = lowpass_fc(omega_regression) + highpass_fc(integral of alpha_neck),  fc = 1 Hz

Valid only BEFORE THE FIRST IMPACT (first sample with head |a| > 3 g, minus 20 ms; this usually
fires when the body lands, 0.08-0.5 s before the head strike): from then on an unmeasured floor
force acts on the head.

Validation (leave-one-trial-out on the 7 gyro falls 51, 53, 54, 56, 57, 59, 60, fall phase):
    method                    peak est/gyro median (range)   corr   RMS [rad/s]
    current regression        1.41 (0.70-3.47)               0.69   1.13
    fusion, 1 Hz crossover    1.19 (0.60-1.38)               0.88   0.72

Side finding: the fitted W is close to an axis swap, gyro x = -neck x, gyro y = neck z,
gyro z = neck y, so the HEAD_GYRO x/y/z labels do not match the neck frame.

Usage (from the project root):
    python new_graphs/omega_fusion.py            # validation table + plot
    python new_graphs/omega_fusion.py --plot 60  # choose the plotted held-out trial
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_head_neck_graphs as M  # noqa: E402

FS = M.FS_MODEL                 # 1 kHz model rate
EDGE = M.FUSION_EDGE            # samples skipped at the record start (filter edge)
CROSSOVER_HZ = M.FUSION_CROSSOVER_HZ
ALPHA_LP_HZ = M.FUSION_ALPHA_LP_HZ
fit_neck, fused_omega = M.fit_neck, M.fused_omega


def lp(x, fc, order=4):
    return sosfiltfilt(butter(order, fc, fs=FS, output="sos"), x, axis=0)


def load(xls: Path) -> dict:
    rec = M.load_crashsoft_xls(xls)
    d = M.fusion_inputs(rec)
    d["gyro"] = M.to_model_rate(rec, M.HEAD_GYRO)
    d["t"] = rec["time"][:: int(round(1.0 / float(np.median(np.diff(rec["time"]))) / FS))][: len(d["F"])]
    return d


def fit_regression(train: list[tuple[int, dict]]) -> M.OmegaModel:
    model = M.OmegaModel()
    model.fit([(n, d["X"], M._lp(d["gyro"], 10.0)) for n, d in train])
    return model


def score(w: np.ndarray, d: dict):
    e = len(w)
    g = lp(d["gyro"], ALPHA_LP_HZ)[:e]
    s = slice(EDGE, e)
    wr, gr = np.linalg.norm(w[s], axis=1), np.linalg.norm(g[s], axis=1)
    return wr.max() / gr.max(), np.corrcoef(wr, gr)[0, 1], np.sqrt(np.mean(np.sum((w[s] - g[s]) ** 2, axis=1)))


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--plot", type=int, default=60, help="held-out trial to plot")
    args = p.parse_args()

    trials = {n: xls for n, _d, xls in M.find_trials()}
    data = {}
    for n in sorted(trials):
        rec_names = M.load_crashsoft_xls(trials[n])["names"]
        if all(c in rec_names for c in M.HEAD_GYRO):
            d = load(trials[n])
            if np.linalg.norm(d["head_g"], axis=1).max() >= M.FALL_THRESHOLD_G:
                data[n] = d
    falls = sorted(data)
    print("gyro falls:", falls)

    rows = {"current regression": [], f"fusion, {CROSSOVER_HZ:g} Hz crossover": []}
    plot = None
    for n in falls:
        train = [k for k in falls if k != n]
        W = fit_neck([data[k] for k in train])
        model = fit_regression([(k, data[k]) for k in train])
        w_fus, w_reg = fused_omega(data[n], W, model)
        rows["current regression"].append(score(w_reg, data[n]))
        rows[f"fusion, {CROSSOVER_HZ:g} Hz crossover"].append(score(w_fus, data[n]))
        if n == args.plot:
            plot = (n, w_fus, model.predict(data[n]["X"]))

    print("\nFall phase, leave-one-trial-out")
    print(f"{'method':26s} peak est/gyro median (range)   corr   RMS [rad/s]")
    for k, v in rows.items():
        v = np.array(v)
        print(f"{k:26s} {np.median(v[:, 0]):.2f} ({v[:, 0].min():.2f}-{v[:, 0].max():.2f})"
              f"               {np.median(v[:, 1]):.2f}   {np.median(v[:, 2]):.2f}")

    W = fit_neck([data[k] for k in falls])
    U, _S, Vt = np.linalg.svd(W[:3])            # moment block: neck Mx, My, Mz -> gyro x, y, z
    print("\nNearest rotation, neck load cell -> gyro axes (rows: neck x, y, z):")
    print(np.round(U @ Vt, 2))

    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        n, w_fus, w_reg = plot
        d = data[n]
        e = len(w_fus)
        t = d["t"]
        fig, ax = plt.subplots(figsize=(8, 3.4))
        ax.plot(t, np.linalg.norm(lp(d["gyro"], ALPHA_LP_HZ), axis=1), color="k", lw=1.3, label="gyro")
        ax.plot(t, np.linalg.norm(w_reg, axis=1), color="0.6", ls="--", label="current regression")
        ax.plot(t[:e], np.linalg.norm(w_fus, axis=1), color="#d1495b", lw=1.6, label="fusion")
        ax.axvline(t[e], color="#2e86ab", ls=":", lw=1)
        ax.set_xlim(t[e] - 3.2, t[e] + 0.6)
        ax.set_xlabel("CrashSoft time [s]")
        ax.set_ylabel("|ω| [rad/s]")
        ax.set_title(f"Trial {n} (held out)", loc="left")
        ax.legend(frameon=False, fontsize=8)
        ax.grid(alpha=0.25)
        out = HERE / f"omega_fusion_trial{n}.png"
        fig.tight_layout()
        fig.savefig(out, dpi=130)
        print(f"\nPlot: {out}")


if __name__ == "__main__":
    main()

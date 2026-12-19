#!/usr/bin/env python3
"""
Head & neck graphs for every fall trial (Trial1 .. Trial62).

Writes two PNGs per trial into  new_graphs/graphs/ :

  Trial<N>_<stamp>_sync_head_neck.png
      Same multi-sensor figure as Image/multi_sensor/Trial<N>_<stamp>_sync.png
      (identical panels 1-3 and 5, produced by synchronization/scripts/sync_dummy_radar.py),
      but panel 4 "Crash-Test Dummy" is replaced by exactly four lines:
        1. head resultant acceleration |a|          [g]
        2. upper neck resultant force |F| (EK6264N) [N]
        3. lower neck resultant force |F| (EX5089)  [N]
        4. head resultant angular velocity |w|      [rad/s]  (measured or estimated)
      The thorax accelerometers (A496270, A496274, A496271) are no longer plotted.

  Trial<N>_<stamp>_head_neck_injury.png
      Head acceleration (x, y, z, resultant), head angular velocity, upper/lower neck
      forces and moments, and a table with HIC15, peak angular acceleration and Nij.
      Left column (whole recording): y-axes fixed per group, so trials can be compared:
      one set of limits for all fall trials, one for all non-fall trials (head peak >= 7 g),
      and upper/lower neck share one force scale and one moment scale. The limits come from
      every trial, also with --trials (per-trial ranges cached in panel_ranges.json).
      Right column (zoom around the head peak): y-axes follow the data.

It also writes  new_graphs/head_neck_metrics.csv  (one row per trial). peak_head_omega_rad_s and
peak_head_alpha_rad_s2 hold measured gyro values only (empty otherwise, see omega_measured);
peak_head_omega_pre_impact_rad_s is measured or estimated (falls only, see omega_source).

Usage (from the project root):
    python new_graphs/make_head_neck_graphs.py              # all trials
    python new_graphs/make_head_neck_graphs.py --trials 1 51 62

The CrashSoft .xls files are read directly in memory: no .csv copies are written
next to them (the standard pipeline would write ~100 MB per trial).

--------------------------------------------------------------------------------
Sensor identification (CrashSoft channel -> body location)
--------------------------------------------------------------------------------
The CrashSoft export only carries generic ISO codes (00TEST000101AC0P ...). The map below
was derived from the recorded data:

  Head accelerometer triad   : A496266 (0105, x), A496269 (0106, y), A496268 (0107, z)
  Thorax accelerometer triad : A496270 (0101, x), A496274 (0102, y), A496271 (0103, z, dead)
      - At floor impact the 0105-0107 channels peak at 100-320 g while 0101/0102 stay at
        3-32 g (head strikes the floor, the thorax does not see such peaks).
      - In the quasi-static trials the two triads track each other axis by axis
        (0101~0105, 0102~0106, 0103~0107): two parallel 3-axis sensors, one per body part.
      - A496271 (0103) is flat zero in every trial (broken), so the thorax has only 2 axes.
  Head angular rate sensors  : 21080 (0305, x), 21097 (0306, y), A1099 (0307, z)
      - trials 51-62: all three axes; trials 49-50: x and y only; trials 1-48: none.
  Upper neck load cell       : EK6264N  (Fx, Fy, Fz, Mx, My, Mz)
  Lower neck load cell       : EX5089   (Fx, Fy, Fz, Mx, My, Mz)
      - When the dummy is tilted only by gravity, the EX5089 bending moment is 5-14x the
        EK6264N moment (e.g. 3.0 vs 0.2 Nm in Trial62), as expected for the lower neck,
        which carries the head weight over the full neck length.

--------------------------------------------------------------------------------
Methods
--------------------------------------------------------------------------------
Filtering: SAE J211-1 phaseless Butterworth CFC filters
  head acceleration CFC 1000, neck forces CFC 1000, neck moments CFC 600,
  Nij inputs CFC 600, angular velocity CFC 180 (angular acceleration = d/dt of it).

Head acceleration "average": the three head channels are orthogonal axes of ONE point,
  so they are combined as the vector resultant |a| = sqrt(ax^2 + ay^2 + az^2) after
  CFC 1000 filtering (the quantity HIC is defined on). An arithmetic mean of the axes
  would depend on how the head is oriented and positive/negative axes would cancel.
  (Like all dummy channels the accelerometers were zeroed at the CrashSoft trigger, so
  quasi-static gravity changes of up to ~1 g appear while the dummy tips over; for impacts
  of 10-300 g this is negligible.)

Neck forces "average": per load cell, the vector resultant of Fx, Fy, Fz (CFC 1000).

Angular velocity where no gyro was recorded (trials 1-50):
  * Trials with a floor impact (head peak >= 7 g): estimated only BEFORE THE FIRST IMPACT
    (first sample with head |a| > 3 g, minus 20 ms; this usually fires when the body lands,
    0.08-0.5 s before the head strike). Fusion of two estimates, both trained on the trials
    that have a 3-axis gyro AND a floor impact:
      omega = lowpass_1Hz(ridge regression) + highpass_1Hz(integral of alpha_neck)
    - ridge regression: inputs are the gravity-tilt rate below, the rate of change of the
      low-passed head/thorax accelerations and the upper/lower neck moments;
    - alpha_neck = [Mx My Mz Fx Fy Fz] (upper neck EK6264N) @ W: before the first impact the
      upper-neck load is the only load with a moment about the head's centre of mass.
    Leave-one-trial-out on the gyro falls, fall phase: peak est/gyro median 1.19 (0.60-1.38),
    r 0.88 (regression alone: 1.41 (0.70-3.47), r 0.69); see omega_fusion.py. After the first
    impact an unmeasured floor force acts on the head, so nothing is estimated there, and the
    peak before the first impact is only a median 50% (range 12-69%) of the true overall peak
    on the gyro falls. The overall peak and the angular acceleration are not reported.
  * Trials without a floor impact: gravity-tilt kinematics, no training. The absolute
    gravity vector in the head frame is recovered with a sphere fit (|f + f0| = 1 g during
    quiet phases); its unit vector u then turns with w_perp = -(u x du/dt). Only rotation
    about the vertical axis is invisible. Check on 51-62: r ~ 0.8 with the gyro.
  Trials 49-50 (only x, y gyro) use the same estimate for the resultant; the two measured
  axes are drawn for reference.

HIC15 : max over t2 - t1 <= 15 ms of (t2 - t1) * [ mean |a| over (t1, t2) ]^2.5, |a| in g.
Nij   : upper neck (EK6264N), CFC 600, occipital condyle moment
        M_oc = My - D * Fx (D = 0.01778 m), Nij = Fz/Fzc + M_oc/Myc, max over the four
        modes NTE / NTF / NCE / NCF. Intercepts: Hybrid III 50th male (FMVSS 208):
        Fzc = 6806 N tension / 6160 N compression, Myc = 310 Nm flexion / 135 Nm extension.
        SIGN CONVENTION ASSUMED: SAE J211 (Fz > 0 tension, My > 0 flexion). Flip
        NECK_FZ_SIGN / NECK_MY_SIGN below if your CrashSoft channel polarities differ.
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import io
import itertools
import json
import os
import re
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402
from scipy.signal import butter, filtfilt, sosfiltfilt  # noqa: E402

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parent
RECORDINGS = PROJECT_ROOT / "recordings"
OUT_DIR = HERE / "graphs"
METRICS_CSV = HERE / "head_neck_metrics.csv"
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "synchronization" / "scripts"))

import sync_dummy_radar as sdr  # noqa: E402
from helpers.crashsoft_loader import DummyData  # noqa: E402

G0 = 9.80665

# --- channel map (see module docstring for how it was derived) ---------------------------
HEAD_ACC = ["A496266", "A496269", "A496268"]          # x, y, z
THORAX_ACC = ["A496270", "A496274", "A496271"]        # x, y, z (z broken)
HEAD_GYRO = ["21080", "21097", "A1099"]               # x, y, z
UPPER_NECK_F = ["EK6264N_Fx", "EK6264N_Fy", "EK6264N_Fz"]
UPPER_NECK_M = ["EK6264N_Mx", "EK6264N_My", "EK6264N_Mz"]
LOWER_NECK_F = ["EX5089_Fx", "EX5089_Fy", "EX5089_Fz"]
LOWER_NECK_M = ["EX5089_Mx", "EX5089_My", "EX5089_Mz"]

# --- injury criteria constants ------------------------------------------------------------
HIC_WINDOW_S = 0.015
NIJ_D_OC_M = 0.01778                                  # Hybrid III 50th upper neck -> condyle
NIJ_FZC_TENSION, NIJ_FZC_COMPRESSION = 6806.0, 6160.0
NIJ_MYC_FLEXION, NIJ_MYC_EXTENSION = 310.0, 135.0
NECK_FZ_SIGN = +1.0                                   # +1: Fz > 0 is tension (SAE J211)
NECK_MY_SIGN = +1.0                                   # +1: My > 0 is flexion (SAE J211)
FALL_THRESHOLD_G = 7.0                                # same fall criterion as sync_dummy_radar

# --- angular-velocity estimation ----------------------------------------------------------
FS_MODEL = 1000.0                                     # model sample rate [Hz]
RIDGE_LAMBDA = 1e-3
IMPACT_G = 3.0                                        # head |a| above this = first impact
IMPACT_PAD_S = 0.02                                   # fall phase ends this long before it
FUSION_EDGE = 50                                      # samples skipped at the start (filter edge)
FUSION_CROSSOVER_HZ = 1.0
FUSION_ALPHA_LP_HZ = 50.0
PRE_IMPACT_LABEL = "peak |ω| before first impact"
PRE_IMPACT_NOTE = "median 50% of the true peak on gyro falls, range 12–69%"
SETUPS_CSV = HERE / "trial_setups.csv"

C_HEAD, C_UN, C_LN, C_W = "#d62728", "#1f77b4", "#2ca02c", "#9467bd"


# ==========================================================================================
# Loading
# ==========================================================================================
_NS = "{http://schemas.openxmlformats.org/spreadsheetml/2006/main}"
_V_RE = re.compile(rb"<v>([^<]*)</v>")
_C_RE = re.compile(rb"<c ([^>]*)>(?:<v>([^<]*)</v>)?</c>")


def load_crashsoft_xls(path: Path) -> dict:
    """Read a CrashSoft zip-based .xls fully in memory.

    Returns dict(time=(n,), names=[...], iso=[...], dim=[...], units=[...], data=(n, ch)) in
    the file's own units (m/s^2, N, Nm, rad/s).
    """
    with zipfile.ZipFile(path) as z:
        ss_root = ET.fromstring(z.read("xl/sharedStrings.xml"))
        ss = ["".join(t.text or "" for t in si.iter(_NS + "t")) for si in ss_root.findall(_NS + "si")]
        raw = z.read("xl/worksheets/sheet1.xml")
    i_data = raw.index(b'<row r="5"')
    rows = re.findall(rb"<row [^>]*>(.*?)</row>", raw[:i_data])
    hdr = [[ss[int(v)] if b't="s"' in a else v.decode() for a, v in _C_RE.findall(r)] for r in rows]
    ncol = len(hdr[0])
    vals = np.array(_V_RE.findall(raw, i_data), dtype=np.float64)
    n = len(vals) // ncol
    arr = vals[: n * ncol].reshape(n, ncol)
    return dict(time=arr[:, 0], names=hdr[0][1:], iso=hdr[1][1:], dim=hdr[2][1:],
                units=hdr[3][1:], data=arr[:, 1:])


def to_dummydata(rec: dict) -> DummyData:
    """Same DummyData the standard loader builds (acceleration channels only, in g)."""
    keep = [k for k, d in enumerate(rec["dim"]) if d.strip().lower() == "acceleration"]
    names = []
    for k in keep:
        iso = rec["iso"][k]
        names.append(f"{rec['names'][k]} ({iso})" if len(iso) >= 8 and not iso.startswith("000000") else rec["names"][k])
    scale = np.array([1.0 / G0 if rec["units"][k].replace(" ", "").lower() in ("m/s^2", "m/s**2", "m/s2") else 1.0
                      for k in keep])
    return DummyData(time_s=rec["time"], data_g=(rec["data"][:, keep] * scale).T.copy(), names=names,
                     units=[rec["units"][k] for k in keep], meta={"source": "xls_in_memory"})


def channels(rec: dict, names: list[str]) -> np.ndarray | None:
    idx = {n: i for i, n in enumerate(rec["names"])}
    if not all(n in idx for n in names):
        return None
    return rec["data"][:, [idx[n] for n in names]]


def find_trials() -> list[tuple[int, Path, Path]]:
    out = []
    for d in RECORDINGS.iterdir():
        m = re.match(r"^Trial(\d+)_\d{8}_\d{6}$", d.name)
        if not (m and d.is_dir()):
            continue
        xls = sorted((d / "dummy").glob("*.xls"))
        if xls:
            out.append((int(m.group(1)), d, xls[0]))
    return sorted(out)


# ==========================================================================================
# Signal processing
# ==========================================================================================
def cfc_filter(x: np.ndarray, fs: float, cfc: float) -> np.ndarray:
    """SAE J211-1 Appendix C phaseless 4-pole Butterworth (run forward and backward)."""
    T = 1.0 / fs
    wd = 2.0 * np.pi * cfc * 2.0775
    wa = np.sin(wd * T / 2.0) / np.cos(wd * T / 2.0)
    den = 1.0 + np.sqrt(2.0) * wa + wa ** 2
    a0 = wa ** 2 / den
    b1 = -2.0 * (wa ** 2 - 1.0) / den
    b2 = (-1.0 + np.sqrt(2.0) * wa - wa ** 2) / den
    return filtfilt([a0, 2 * a0, a0], [1.0, -b1, -b2], x, axis=0, padlen=min(len(x) - 1, 500))


def zero_pre_trigger(x: np.ndarray, t: np.ndarray) -> np.ndarray:
    pre = t < 0.0
    if pre.sum() < 20:
        pre = np.arange(len(t)) < 200
    return x - np.median(x[pre], axis=0)


def hic15(t: np.ndarray, a_g: np.ndarray, window_s: float = HIC_WINDOW_S):
    """Return (HIC, t1, t2)."""
    dt = float(np.median(np.diff(t)))
    a = np.maximum(a_g, 0.0)
    c = np.concatenate([[0.0], np.cumsum(a) * dt])
    best = (0.0, float(t[0]), float(t[0]))
    for L in range(1, int(round(window_s / dt)) + 1):
        dur = L * dt
        avg = (c[L:] - c[:-L]) / dur
        h = dur * avg ** 2.5
        i = int(np.argmax(h))
        if h[i] > best[0]:
            best = (float(h[i]), float(t[i]), float(t[i]) + dur)
    return best


def nij(fx, fz, my):
    """Upper-neck Nij. Returns dict with max value, mode and time index."""
    fz_s = NECK_FZ_SIGN * fz
    moc = NECK_MY_SIGN * my - NIJ_D_OC_M * fx
    fz_n = np.where(fz_s >= 0, fz_s / NIJ_FZC_TENSION, -fz_s / NIJ_FZC_COMPRESSION)
    m_n = np.where(moc >= 0, moc / NIJ_MYC_FLEXION, -moc / NIJ_MYC_EXTENSION)
    val = fz_n + m_n
    i = int(np.argmax(val))
    mode = ("T" if fz_s[i] >= 0 else "C") + ("F" if moc[i] >= 0 else "E")
    modes = {}
    for k, (fm, mm) in {"NTE": (fz_s >= 0, moc < 0), "NTF": (fz_s >= 0, moc >= 0),
                        "NCE": (fz_s < 0, moc < 0), "NCF": (fz_s < 0, moc >= 0)}.items():
        sel = fm & mm
        modes[k] = float(val[sel].max()) if sel.any() else 0.0
    return dict(value=float(val[i]), mode="N" + mode, idx=i, modes=modes)


# ==========================================================================================
# Angular velocity estimation (trials without a 3-axis gyro)
# ==========================================================================================
def _lp(x, fc, fs=FS_MODEL, order=2):
    return sosfiltfilt(butter(order, fc, fs=fs, output="sos"), x, axis=0)


def to_model_rate(rec: dict, names: list[str]) -> np.ndarray | None:
    """Anti-alias (200 Hz), decimate 20 kHz -> 1 kHz, zero at the pre-trigger rest."""
    x = channels(rec, names)
    if x is None:
        return None
    fs = 1.0 / float(np.median(np.diff(rec["time"])))
    step = int(round(fs / FS_MODEL))
    xd = sosfiltfilt(butter(4, 200.0, fs=fs, output="sos"), x, axis=0)[::step]
    return zero_pre_trigger(xd, rec["time"][::step])


def _sphere_f0(F: np.ndarray) -> np.ndarray:
    best = None
    for s in itertools.product([1, -1], repeat=3):
        r = least_squares(lambda f0: np.linalg.norm(F + f0, axis=1) - G0, np.array(s) * G0 / np.sqrt(3))
        if best is None or r.cost < best.cost:
            best = r
    return best.x


def tilt_omega(head_acc_1k: np.ndarray) -> np.ndarray:
    """Gravity-tilt angular velocity (rad/s, head-accelerometer frame) from 1 kHz head accel."""
    dt = 1.0 / FS_MODEL
    F = _lp(head_acc_1k, 3.0)
    hf = np.linalg.norm(head_acc_1k - F, axis=1)
    quiet = hf < np.percentile(hf, 60)
    f0 = _sphere_f0(F[::5][quiet[::5]])
    Fa = F + f0
    n = np.linalg.norm(Fa, axis=1)
    u = Fa / n[:, None]
    w = -np.cross(u, np.gradient(u, dt, axis=0))
    ok = (np.abs(n - G0) < 0.12 * G0) & (_lp(hf, 3.0) < 2.0)   # accelerometer ~ gravity only
    idx = np.arange(len(w))
    if ok.any():
        for k in range(3):
            w[~ok, k] = np.interp(idx[~ok], idx[ok], w[ok, k])
    else:
        w[:] = 0.0
    return _lp(w, 3.0)


def omega_features(rec: dict) -> np.ndarray:
    head = to_model_rate(rec, HEAD_ACC)
    thor = to_model_rate(rec, THORAX_ACC[:2])
    mom = to_model_rate(rec, UPPER_NECK_M + LOWER_NECK_M)
    wt = tilt_omega(head)
    acc = _lp(np.c_[head, thor], 3.0)
    dacc = np.gradient(acc, 1.0 / FS_MODEL, axis=0)
    return np.c_[wt, dacc, _lp(mom, 3.0), np.ones(len(wt))]


class OmegaModel:
    """Ridge regression w = X B, trained on fall trials that have a 3-axis head gyro, plus the
    neck load cell -> head angular acceleration map W used by the fall-phase fusion."""

    def __init__(self):
        self.B = None
        self.trained_on: list[int] = []
        self.W_neck = None           # 6 x 3: [Mx My Mz Fx Fy Fz] (upper neck) -> alpha, gyro frame

    def fit(self, samples: list[tuple[int, np.ndarray, np.ndarray]]):
        X = np.vstack([s[1] for s in samples])
        Y = np.vstack([s[2] for s in samples])
        lam = RIDGE_LAMBDA * np.trace(X.T @ X) / X.shape[1]
        self.B = np.linalg.solve(X.T @ X + lam * np.eye(X.shape[1]), X.T @ Y)
        self.trained_on = [s[0] for s in samples]

    def predict(self, X: np.ndarray) -> np.ndarray:
        return X @ self.B


def gyro_target(rec: dict) -> np.ndarray | None:
    g = to_model_rate(rec, HEAD_GYRO)
    return None if g is None else _lp(g, 10.0)


# --- fall-phase fusion: regression + neck load cell (validated in omega_fusion.py) --------
def fusion_inputs(rec: dict) -> dict:
    """Model-rate (1 kHz) head acceleration [g] and upper-neck forces / moments, plus the
    regression features X."""
    return dict(head_g=to_model_rate(rec, HEAD_ACC) / G0,
                F=to_model_rate(rec, UPPER_NECK_F),
                Mm=to_model_rate(rec, UPPER_NECK_M),
                X=omega_features(rec))


def first_impact(head_g: np.ndarray) -> tuple[int, int | None]:
    """(end of the fall phase, index of the first impact) at the model rate. First impact =
    first sample with head |a| > IMPACT_G; the fall phase ends IMPACT_PAD_S before it."""
    hit = np.where(np.linalg.norm(head_g, axis=1) > IMPACT_G)[0]
    hit = hit[hit > FUSION_EDGE]
    if not len(hit):
        return len(head_g) - FUSION_EDGE, None
    return int(hit[0] - IMPACT_PAD_S * FS_MODEL), int(hit[0])


def neck_design(d: dict) -> np.ndarray:
    return np.c_[_lp(d["Mm"], FUSION_ALPHA_LP_HZ, order=4), _lp(d["F"], FUSION_ALPHA_LP_HZ, order=4)]


def fit_neck(train: list[dict]) -> np.ndarray:
    """Least-squares W (6 x 3) from gyro falls, fall phase only; each dict also needs 'gyro'."""
    X, Y = [], []
    for d in train:
        e, _ = first_impact(d["head_g"])
        X.append(neck_design(d)[FUSION_EDGE:e])
        Y.append(np.gradient(_lp(d["gyro"], FUSION_ALPHA_LP_HZ, order=4), 1.0 / FS_MODEL, axis=0)[FUSION_EDGE:e])
    return np.linalg.lstsq(np.vstack(X), np.vstack(Y), rcond=None)[0]


def fused_omega(d: dict, W: np.ndarray, model: OmegaModel, fc: float = FUSION_CROSSOVER_HZ):
    """Fall-phase angular velocity (gyro frame), samples [0, end of fall phase).
    Returns (fused, regression over the same samples)."""
    e, _ = first_impact(d["head_g"])
    w_reg = model.predict(d["X"])[:e]
    w_neck = np.cumsum(neck_design(d)[:e] @ W, axis=0) / FS_MODEL
    return _lp(w_reg, fc) + (w_neck - _lp(w_neck, fc)), w_reg


# ==========================================================================================
# Per-trial analysis
# ==========================================================================================
def analyse(rec: dict, model: OmegaModel | None) -> dict:
    t = rec["time"]
    fs = 1.0 / float(np.median(np.diff(t)))
    r = dict(t=t, fs=fs)

    acc = cfc_filter(zero_pre_trigger(channels(rec, HEAD_ACC), t), fs, 1000) / G0
    r["head_acc_g"] = acc
    r["head_res_g"] = np.linalg.norm(acc, axis=1)

    for key, fch, mch in (("un", UPPER_NECK_F, UPPER_NECK_M), ("ln", LOWER_NECK_F, LOWER_NECK_M)):
        f = zero_pre_trigger(channels(rec, fch), t)
        m = zero_pre_trigger(channels(rec, mch), t)
        r[f"{key}_F"] = cfc_filter(f, fs, 1000)
        r[f"{key}_M"] = cfc_filter(m, fs, 600)
        r[f"{key}_Fres"] = np.linalg.norm(r[f"{key}_F"], axis=1)
        r[f"{key}_F600"] = cfc_filter(f, fs, 600)

    # ---- head angular velocity ----
    is_fall = float(r["head_res_g"].max()) >= FALL_THRESHOLD_G
    r["is_fall"] = is_fall
    gyro = channels(rec, HEAD_GYRO)
    partial = [n for n in HEAD_GYRO if n in rec["names"]]
    edge = int(0.01 * fs)
    t1k = t[:: int(round(fs / FS_MODEL))]
    # first impact (falls): where the fall phase ends, for measured and estimated ω alike
    r["t_first_impact"] = r["t_pre_end"] = None
    if is_fall:
        i_end, i_imp = first_impact(to_model_rate(rec, HEAD_ACC) / G0)
        if i_imp is not None:
            r["t_first_impact"], r["t_pre_end"] = float(t1k[i_imp]), float(t1k[i_end])
    r["omega_fused"] = False
    if gyro is not None:
        w = cfc_filter(zero_pre_trigger(gyro, t), fs, 180)
        r.update(omega=w, omega_t=t, omega_source="measured (3-axis gyro)", omega_measured=True,
                 omega_frame="gyro x/y/z")
    else:
        if (is_fall and r["t_first_impact"] is not None and model is not None and model.B is not None
                and model.W_neck is not None):
            w, _ = fused_omega(fusion_inputs(rec), model.W_neck, model)
            src = ("estimated before first impact: neck load cell + regression fusion "
                   f"(trained on gyro falls {_ranges(model.trained_on)})")
            frame = "gyro x/y/z (estimated)"
            r["omega_fused"] = True
        else:
            w = tilt_omega(to_model_rate(rec, HEAD_ACC))
            src = "estimated: gravity-tilt kinematics of head accelerometer"
            frame = "head-accelerometer frame (estimated)"
        r.update(omega=w, omega_t=t1k[: len(w)], omega_source=src, omega_measured=False, omega_frame=frame)
        edge = int(0.01 * FS_MODEL)
        if partial:
            r["omega_partial"] = (partial, cfc_filter(zero_pre_trigger(channels(rec, partial), t), fs, 180))
    r["omega_res"] = np.linalg.norm(r["omega"], axis=1)

    # ---- criteria ----
    r["hic"] = hic15(t, r["head_res_g"])
    r["nij"] = nij(r["un_F600"][:, 0], r["un_F600"][:, 2], r["un_M"][:, 1])

    # peak |ω| before the first impact: the like-for-like value for measured and estimated falls
    r["peak_omega_pre"] = None
    if r["t_pre_end"] is not None:
        wt = r["omega_t"]
        sel = np.nonzero((wt < r["t_pre_end"]) & (wt >= wt[0] + FUSION_EDGE / FS_MODEL))[0]
        if len(sel):
            i_p = sel[int(np.argmax(r["omega_res"][sel]))]
            r["peak_omega_pre"] = (float(r["omega_res"][i_p]), float(wt[i_p]))

    if r["omega_fused"]:
        # Fall phase only: the overall peak (at or after impact) and α are not estimated.
        r["alpha_res"] = None
        r["peak_alpha"] = None
        r["alpha_note"] = "not estimated without a gyro"
        r["peak_omega"] = None
    else:
        dt_w = float(np.median(np.diff(r["omega_t"])))
        ares = np.linalg.norm(np.gradient(r["omega"], dt_w, axis=0), axis=1)
        ares[:edge] = 0.0
        ares[-edge:] = 0.0                             # filter edge effects at record ends
        r["alpha_res"] = ares
        i_a = int(np.argmax(ares))
        r["peak_alpha"] = (float(ares[i_a]), float(r["omega_t"][i_a]))
        r["alpha_note"] = ("measured gyro, CFC 180, d/dt" if r["omega_measured"]
                           else "d/dt of estimated ω (low-motion trial)")
        i_w = int(np.argmax(r["omega_res"]))
        r["peak_omega"] = (float(r["omega_res"][i_w]), float(r["omega_t"][i_w]))
    i_h = int(np.argmax(r["head_res_g"]))
    r["peak_head"] = (float(r["head_res_g"][i_h]), float(t[i_h]))
    return r


def _ranges(nums: list[int]) -> str:
    nums = sorted(nums)
    return ", ".join(str(n) for n in nums)


# ==========================================================================================
# Plot set 1: original multi-sensor figure with a new panel 4
# ==========================================================================================
def _head_plot_curve(res_g: np.ndarray, fs: float) -> np.ndarray:
    """Same display filtering as the original dummy panel (20 Hz low-g, raw above 5 g)."""
    return sdr.filter_dummy_triax_for_plot(res_g[None, :], fs)[0]


def _neck_plot_curve(f_res: np.ndarray, fs: float) -> np.ndarray:
    """Display filter for the overview panel: 20 Hz low-pass below 200 N (hides load-cell
    noise in quiet phases), raw CFC 1000 above 500 N (impact peaks untouched), blended between."""
    lo = np.maximum(0.0, filtfilt(*butter(4, 20.0 / (0.5 * fs)), f_res))
    w = np.clip((f_res - 200.0) / 300.0, 0.0, 1.0)
    return w * f_res + (1.0 - w) * lo


def redraw_dummy_panel(fig, r: dict, title_suffix: str) -> float | None:
    """Replace the dummy panel in the figure; returns the dummy->plot time shift."""
    ax = next((a for a in fig.axes if "Crash-Test Dummy" in a.get_title()), None)
    if ax is None:
        return None
    lines = [ln for ln in ax.get_lines() if len(ln.get_xdata()) == len(r["t"])]
    if not lines:
        return None
    shift = float(lines[0].get_xdata()[0] - r["t"][0])
    xlim = ax.get_xlim()
    title = ax.get_title()
    panel_no = title.split(".")[0]
    markers = _grab_event_markers(ax)
    r["t0_label"] = next((tx["s"].strip() for tx in markers["texts"] if tx["s"].strip().startswith("T0")), None)
    ax.cla()

    t_plot = r["t"] + shift
    head = _head_plot_curve(r["head_res_g"], r["fs"])
    l1, = ax.plot(t_plot, head, lw=1.1, color=C_HEAD, label="Head resultant |a| [g] (CFC 1000)")
    peak_g = r["peak_head"][0]
    use_log = r["is_fall"]
    if use_log:
        ax.set_yscale("symlog", linthresh=0.1, linscale=0.5)
        y_top = max(peak_g * 1.4, 2.0)
        ax.set_ylim(0.0, y_top)
        ticks = [tk for tk in (0, 0.1, 1, 10, 100) if tk <= y_top]
        ax.set_yticks(ticks)
        ax.set_yticklabels([str(tk) for tk in ticks])
        ax.set_ylabel("Head |a| [g]\n(log scale)", color=C_HEAD)
        t_imp = r["peak_head"][1] + shift
        if xlim[0] <= t_imp <= xlim[1]:
            ax.axvline(t_imp, color="crimson", ls=":", lw=1.2, alpha=0.85)
            ax.text(t_imp - 0.05, peak_g * 0.92, f"Head Impact ({peak_g:.0f} g) ", color="crimson",
                    ha="right", va="top", fontsize=8, fontweight="bold")
    else:
        ax.set_ylabel("Head |a| [g]", color=C_HEAD)
    ax.tick_params(axis="y", labelcolor=C_HEAD)

    ax_f = ax.twinx()
    l2, = ax_f.plot(t_plot, _neck_plot_curve(r["un_Fres"], r["fs"]), lw=1.0, color=C_UN, alpha=0.9, label="Upper neck |F| [N] (EK6264N)", zorder=2)
    l3, = ax_f.plot(t_plot, _neck_plot_curve(r["ln_Fres"], r["fs"]), lw=1.0, color=C_LN, alpha=0.9, label="Lower neck |F| [N] (EX5089)")
    ax_f.set_ylabel("Neck |F| [N]", fontsize=8)
    ax_f.tick_params(axis="y", labelsize=8)
    ax_f.set_ylim(bottom=0.0)

    ax_w = ax.twinx()
    ax_w.spines["right"].set_position(("axes", 1.075))
    w_lbl = "Head |ω| [rad/s] " + ("(gyro)" if r["omega_measured"] else
                                   "(estimated, before first impact)" if r["omega_fused"] else "(estimated)")
    l4, = ax_w.plot(r["omega_t"] + shift, r["omega_res"], lw=1.3, color=C_W,
                    ls="-" if r["omega_measured"] else "--", label=w_lbl)
    if r["omega_fused"]:
        ax_w.axvline(r["t_first_impact"] + shift, color=C_W, ls=":", lw=1.0, alpha=0.85)
    ax_w.set_ylabel("Head |ω| [rad/s]", color=C_W, fontsize=8)
    ax_w.tick_params(axis="y", labelcolor=C_W, labelsize=8)
    ax_w.set_ylim(bottom=0.0)

    ax.set_xlim(*xlim)
    ax.set_title(f"{panel_no}. Crash-Test Dummy — Head Acceleration, Neck Forces & Head Angular Velocity{title_suffix}",
                 pad=20, fontweight="bold")
    ax.legend(handles=[l1, l2, l3, l4], loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=7.5,
              ncol=4, frameon=False)
    ax.grid(True, alpha=0.25)
    _restore_event_markers(ax, markers)
    ax.tick_params(labelbottom=True)
    return shift


def _is_vline(ln) -> bool:
    x = np.asarray(ln.get_xdata(), dtype=float)
    return len(x) == 2 and x[0] == x[1] and list(ln.get_ydata()) == [0, 1]


def _grab_event_markers(ax) -> dict:
    """Save the T0 / radar event lines and labels sync_dummy_radar drew on this panel, so
    they survive ax.cla(). The old 'Floor Impact' marker is skipped: it is redrawn as
    'Head Impact' from the head resultant."""
    vlines = [dict(x=float(ln.get_xdata()[0]), color=ln.get_color(), ls=ln.get_linestyle(),
                   lw=ln.get_linewidth(), alpha=ln.get_alpha())
              for ln in ax.get_lines() if _is_vline(ln) and ln.get_color() != "crimson"]
    texts = [dict(x=float(tx.get_position()[0]), s=tx.get_text(), color=tx.get_color(),
                  rotation=tx.get_rotation(), ha=tx.get_ha(), fontsize=tx.get_fontsize(),
                  fontweight=tx.get_fontweight())
             for tx in ax.texts if "Impact" not in tx.get_text()]
    return dict(vlines=vlines, texts=texts)


def _restore_event_markers(ax, markers: dict):
    """Redraw the saved markers; labels are pinned to the top of the panel (axes coords),
    so they stay in place whatever the new y-scale (linear or symlog) is."""
    top = matplotlib.transforms.blended_transform_factory(ax.transData, ax.transAxes)
    for v in markers["vlines"]:
        ax.axvline(v["x"], color=v["color"], ls=v["ls"], lw=v["lw"], alpha=v["alpha"])
    for tx in markers["texts"]:
        ax.text(tx["x"], 1.0, tx["s"], transform=top, color=tx["color"], rotation=tx["rotation"],
                va="top", ha=tx["ha"], fontsize=tx["fontsize"], fontweight=tx["fontweight"])


def make_set1(trial_dir: Path, xls: Path, dd: DummyData, r: dict, out_png: Path, title_suffix: str):
    """Run the unchanged synchronization + plot code, swap panel 4, save to out_png."""
    state = {"shift": None, "saved": False}
    real_savefig = plt.savefig

    def hooked_savefig(fname, *a, **kw):
        if state["saved"]:
            return                                   # skip the Image/multi_sensor copy
        fig = plt.gcf()
        state["shift"] = redraw_dummy_panel(fig, r, title_suffix)
        fig.tight_layout(h_pad=1.5)
        real_savefig(out_png, *a, **kw)
        state["saved"] = True

    tmp = Path(tempfile.mkdtemp(prefix="head_neck_sync_"))
    argv = sys.argv
    orig = (sdr.load_crashsoft, sdr.convert_excel_to_csv)
    try:
        sdr.load_crashsoft = lambda *_a, **_k: dd
        sdr.convert_excel_to_csv = lambda *_a, **_k: None
        plt.savefig = hooked_savefig
        sys.argv = ["sync_dummy_radar.py", "--trial-dir", str(trial_dir), "--dummy", str(xls),
                    "--outdir", str(tmp), "--time-ref", "dummy", "--no-show"]
        log = io.StringIO()
        with contextlib.redirect_stdout(log):
            sdr.main()
    finally:
        sys.argv = argv
        plt.savefig = real_savefig
        sdr.load_crashsoft, sdr.convert_excel_to_csv = orig
        plt.close("all")
        shutil.rmtree(tmp, ignore_errors=True)
    if not state["saved"]:
        raise RuntimeError("sync_dummy_radar did not produce a figure")
    return state["shift"]


# ==========================================================================================
# Plot set 2: head & neck injury figure
# ==========================================================================================
N_PANELS = 6
NECK_SHARED = ((2, 4), (3, 5))          # upper/lower neck forces, upper/lower neck moments
YLIM_PAD = 0.05


def panel_ranges(r: dict) -> list[tuple[float, float]]:
    """(min, max) of everything drawn in each of the 6 time-series panels of make_set2."""
    def mm(*arrs):
        a = np.concatenate([np.ravel(x) for x in arrs])
        return float(np.nanmin(a)), float(np.nanmax(a))
    w = [r["omega"], r["omega_res"]] + ([r["omega_partial"][1]] if "omega_partial" in r else [])
    return [mm(r["head_acc_g"], r["head_res_g"]), mm(*w),
            mm(r["un_F"], r["un_Fres"]), mm(r["un_M"]),
            mm(r["ln_F"], r["ln_Fres"]), mm(r["ln_M"])]


def group_ylims(entries: list[dict]) -> dict[bool, tuple[list[tuple[float, float]], int]]:
    """Shared y-limits per group (fall / no fall): min and max over every trial in the group,
    plus a 5 % margin; upper and lower neck share one force scale and one moment scale.
    Trials whose dummy file is marked INVALID do not set the limits.
    Returns {is_fall: (limits per panel, number of trials that set them)}."""
    out = {}
    for fall in (True, False):
        rs = [e["ranges"] for e in entries if e["fall"] == fall and not e["invalid"]]
        if not rs:
            continue
        lims = [(min(x[k][0] for x in rs), max(x[k][1] for x in rs)) for k in range(N_PANELS)]
        for grp in NECK_SHARED:
            lo, hi = min(lims[k][0] for k in grp), max(lims[k][1] for k in grp)
            for k in grp:
                lims[k] = (lo, hi)
        pad = [YLIM_PAD * (hi - lo + 1e-9) for lo, hi in lims]
        out[fall] = ([(lo - p, hi + p) for (lo, hi), p in zip(lims, pad)], len(rs))
    return out


# --- per-trial panel ranges, cached so a --trials subset still uses all-trial limits -------
RANGES_CACHE = HERE / "panel_ranges.json"
RANGES_VERSION = 2                       # bump when analyse() changes what is plotted


def _range_entry(xls: Path, r: dict) -> dict:
    return dict(version=RANGES_VERSION, xls=xls.name, mtime=xls.stat().st_mtime, fall=bool(r["is_fall"]),
                invalid="invalid" in xls.name.lower(), ranges=panel_ranges(r))


def load_ranges(trials, model: OmegaModel) -> dict:
    cache = {}
    if RANGES_CACHE.exists():
        with open(RANGES_CACHE, encoding="utf-8") as f:
            cache = json.load(f)
    stale = [(n, d, x) for n, d, x in trials
             if not ((e := cache.get(d.name)) and e["version"] == RANGES_VERSION and e["xls"] == x.name
                     and e["mtime"] == x.stat().st_mtime)]
    for k, (num, d, xls) in enumerate(stale, 1):
        print(f"   y-limit pass [{k}/{len(stale)}] {d.name}")
        cache[d.name] = _range_entry(xls, analyse(load_crashsoft_xls(xls), model))
    if stale:
        save_ranges(cache)
    return cache


def save_ranges(cache: dict):
    with open(RANGES_CACHE, "w", encoding="utf-8") as f:
        json.dump(dict(sorted(cache.items(), key=lambda kv: int(re.match(r"Trial(\d+)", kv[0]).group(1)))),
                  f, indent=1)


def make_set2(trial_name: str, r: dict, shift: float | None, out_png: Path, title_suffix: str,
              ylims: list[tuple[float, float]] | None = None, ylim_note: str = ""):
    """Left column: whole recording, y-axes fixed per group (ylims). Right column: zoom
    +-0.25 s around the head peak, y-axes follow the data."""
    sh = 0.0 if shift is None else shift
    t = r["t"] + sh
    wt = r["omega_t"] + sh
    xlab = "Time Relative to Contact T0 [s]" if shift is not None else "CrashSoft Time [s]"
    t_pk = r["peak_head"][1] + sh
    zoom = (t_pk - 0.25, t_pk + 0.25)
    h, t1, t2 = r["hic"]
    nj = r["nij"]
    i_n = nj["idx"]
    comp_c = ["#1f77b4", "#2ca02c", "#ff7f0e"]
    ls_w = "-" if r["omega_measured"] else "--"

    fig = plt.figure(figsize=(16, 22))
    gs = fig.add_gridspec(7, 2, height_ratios=[1, 1, 1, 1, 1, 1, 0.75], width_ratios=[2.3, 1],
                          hspace=0.62, wspace=0.12, top=0.945, bottom=0.05)
    titles = ["1. Head Linear Acceleration (CFC 1000)",
              "2. Head Angular Velocity — " + (f"estimated, {PRE_IMPACT_LABEL} ({PRE_IMPACT_NOTE})"
                                                if r["omega_fused"] else r["omega_source"]),
              "3. Upper Neck Forces (EK6264N, CFC 1000)",
              "4. Upper Neck Moments (EK6264N, CFC 600)",
              "5. Lower Neck Forces (EX5089, CFC 1000)",
              "6. Lower Neck Moments (EX5089, CFC 600)"]
    ylabels = ["Head accel. [g]", "Head ω [rad/s]", "Force [N]", "Moment [Nm]", "Force [N]", "Moment [Nm]"]

    def draw(row, a):
        if row == 0:
            for k, (n, c) in enumerate(zip(["x (A496266)", "y (A496269)", "z (A496268)"], comp_c)):
                a.plot(t, r["head_acc_g"][:, k], lw=0.8, color=c, alpha=0.8, label=f"a{n}")
            a.plot(t, r["head_res_g"], lw=1.2, color="k", label="|a| resultant")
            if h > 0:
                a.axvspan(t1 + sh, t2 + sh, color="gold", alpha=0.6, label=f"HIC15 window (HIC={h:.0f})")
        elif row == 1:
            for k, c in enumerate(comp_c):
                a.plot(wt, r["omega"][:, k], lw=0.8, color=c, ls=ls_w, alpha=0.8, label=f"ω{'xyz'[k]}")
            a.plot(wt, r["omega_res"], lw=1.3, color=C_W, ls=ls_w, label="|ω| resultant")
            if r["t_first_impact"] is not None:
                a.axvline(r["t_first_impact"] + sh, color=C_W, ls=":", lw=1.1,
                          label=f"first impact (head |a| > {IMPACT_G:g} g)")
            if "omega_partial" in r:
                names, wp = r["omega_partial"]
                for k, n in enumerate(names):
                    a.plot(t, wp[:, k], lw=0.9, color="0.35", alpha=0.7, label=f"measured {n}")
        else:
            key, kind = {2: ("un_F", "F"), 3: ("un_M", "M"), 4: ("ln_F", "F"), 5: ("ln_M", "M")}[row]
            for k, c in enumerate(comp_c):
                a.plot(t, r[key][:, k], lw=0.9, color=c, label=f"{kind}{'xyz'[k]}")
            if kind == "F":
                a.plot(t, np.linalg.norm(r[key], axis=1), lw=1.1, color="k", alpha=0.8, label="|F| resultant")
            a.axhline(0.0, color="#9ca3af", ls=":", lw=0.8)
            if row in (2, 3):
                a.axvline(t[i_n], color="crimson", ls=":", lw=1.0, label=f"Nij max ({nj['value']:.2f})")
        if shift is not None:
            a.axvline(0.0, color="#008080", lw=1.2, alpha=0.85)
        a.grid(True, alpha=0.25)

    for row in range(6):
        a_full = fig.add_subplot(gs[row, 0])
        a_zoom = fig.add_subplot(gs[row, 1])
        for a in (a_full, a_zoom):
            draw(row, a)
        # T0 (contact = dummy motion onset) is always in view: when the dummy recording starts after it,
        # the axis starts just before 0 and the strip before the data stays empty.
        x_lo = min(float(t[0]), -0.15) if shift is not None else float(t[0])
        a_full.set_xlim(x_lo, t[-1])
        if ylims is not None:
            a_full.set_ylim(*ylims[row])
        if shift is not None:
            t0_lbl = r.get("t0_label") or "T0: Contact (0.00s)"
            a_full.text(0.0, 0.98, f" {t0_lbl}", transform=matplotlib.transforms.blended_transform_factory(
                a_full.transData, a_full.transAxes), rotation=90, va="top", ha="left", color="#008080",
                fontsize=7.5, fontweight="bold")
        a_zoom.set_xlim(*zoom)
        # y-limits of the zoom from the data inside the zoom window
        ys = [ln.get_ydata()[(ln.get_xdata() >= zoom[0]) & (ln.get_xdata() <= zoom[1])]
              for ln in a_zoom.get_lines() if len(ln.get_xdata()) > 2]
        ys = [y for y in ys if len(y)]
        ys = np.concatenate(ys) if ys else np.array([0.0])
        lo, hi = float(np.nanmin(ys)), float(np.nanmax(ys))
        pad = 0.08 * (hi - lo + 1e-9)
        a_zoom.set_ylim(lo - pad, hi + pad)
        a_full.set_ylabel(ylabels[row])
        a_full.set_title(titles[row], fontweight="bold", pad=22, loc="left")
        a_zoom.set_title(f"zoom ±0.25 s around head peak", fontsize=9, pad=4)
        a_full.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=7.5, ncol=6, frameon=False)
        if row == 5:
            a_full.set_xlabel(xlab)
            a_zoom.set_xlabel(xlab)

    at = fig.add_subplot(gs[6, :])
    at.axis("off")
    rows = [
        ["HIC15", f"{h:.1f}", f"{t1 + sh:.4f} – {t2 + sh:.4f} s ({(t2 - t1) * 1000:.1f} ms)",
         "computed on the head resultant |a| (below)"],
        ["Peak head |a|", f"{r['peak_head'][0]:.1f} g", f"{r['peak_head'][1] + sh:.4f} s",
         "resultant √(ax²+ay²+az²) of all 3 head axes (magnitude, not a mean)"],
        ["Peak angular acceleration |α|"] + (
            [f"{r['peak_alpha'][0]:.0f} rad/s²", f"{r['peak_alpha'][1] + sh:.4f} s"] if r["peak_alpha"] else ["–", "–"])
        + [r["alpha_note"]],
    ]
    if r["peak_omega"] is not None:
        rows.append(["Peak angular velocity |ω|", f"{r['peak_omega'][0]:.2f} rad/s",
                     f"{r['peak_omega'][1] + sh:.4f} s", r["omega_source"]])
    if r["peak_omega_pre"] is not None:
        rows.append([PRE_IMPACT_LABEL[0].upper() + PRE_IMPACT_LABEL[1:], f"{r['peak_omega_pre'][0]:.2f} rad/s",
                     f"{r['peak_omega_pre'][1] + sh:.4f} s",
                     ("estimated; " if r["omega_fused"] else "measured; ") + PRE_IMPACT_NOTE])
    rows += [
        ["Nij (upper neck)", f"{nj['value']:.3f}", f"{nj['mode']} at {t[i_n]:.4f} s",
         "  ".join(f"{k}={v:.3f}" for k, v in nj["modes"].items())],
    ]
    col_w = [0.19, 0.10, 0.19, 0.40]                       # 88 % of the width, centred
    tab = at.table(cellText=rows, colLabels=["Criterion", "Value", "Time", "Note"], loc="upper center",
                   cellLoc="center", colWidths=col_w)
    tab.auto_set_font_size(False)
    tab.set_fontsize(9)
    tab.scale(1.0, 1.55)
    for (row_i, col_i), cell in tab.get_celld().items():
        if row_i == 0:
            cell.set_text_props(fontweight="bold")
            cell.set_facecolor("#f0f0f0")
        elif col_i in (0, 3):                                # long text columns read better left-aligned
            cell.set_text_props(ha="left")
            cell.PAD = 0.03
    x_left = 0.5 - sum(col_w) / 2
    at.text(x_left, 1.02, "7. Injury Criteria", fontweight="bold", fontsize=12, transform=at.transAxes, va="bottom")
    notes = ["Nij: Hybrid III 50th intercepts (Fzc 6806 / 6160 N, Myc 310 / 135 Nm), M_oc = My − 0.01778·Fx, "
             "SAE J211 sign convention assumed (Fz > 0 tension, My > 0 flexion).  "
             f"Angular velocity frame: {r['omega_frame']}."]
    if r["omega_fused"]:
        notes.append(f"Angular velocity {r['omega_source']}; nothing is estimated after the first impact.")
    if ylim_note:
        notes.append(ylim_note)
    if shift is not None:
        notes.append("T0 = contact: the dummy's motion onset, placed on the laptop clock via the pressure-mat "
                     f"unloading onset minus {sdr.MAT_ONSET_DELAY_S:.3f} s (same sync for hardware and software triggers).")
    y0 = -0.30 - 0.22 * max(0, len(rows) - 5)              # one table row lower per extra row
    for k, txt in enumerate(notes):
        at.text(0.5, y0 - 0.10 * k, txt, fontsize=7.5, transform=at.transAxes, va="top", ha="center", color="0.3")
    if r.get("zero_may_include_motion"):
        at.text(0.5, y0 - 0.02 - 0.10 * len(notes), "Software trigger and the dummy was probably already moving at the "
                "record start: the 0.1 s pre-trigger zero of every channel may include motion (offsets in a, F, M and ω).",
                fontsize=8, transform=at.transAxes, va="top", ha="center", color="#b8282a", fontweight="bold")
    fig.suptitle(f"{trial_name} — Head & Neck Injury Assessment{title_suffix}", fontsize=15, fontweight="bold", y=0.99)
    fig.savefig(out_png, dpi=130, bbox_inches="tight", pad_inches=0.35)
    plt.close(fig)

# ==========================================================================================
# Main
# ==========================================================================================
def trigger_types() -> dict[int, str]:
    """Trial -> 'software' / 'hardware' from trial_setups.csv (transcribed TrialsNotes)."""
    if not SETUPS_CSV.exists():
        return {}
    with open(SETUPS_CSV, newline="", encoding="utf-8") as f:
        return {int(row["trial"]): row["trigger"] for row in csv.DictReader(f)}


def pre_trigger_motion(rec: dict) -> bool:
    """sync_dummy_radar's moving_at_start: the dummy was probably already moving when the file
    starts (late software click), so the 0.1 s pre-trigger zero of every channel may include motion."""
    return bool(sdr.detect_dummy_motion_onset_v2(to_dummydata(rec))["moving_at_start"])


def train_omega_model(trials) -> OmegaModel:
    model = OmegaModel()
    samples, neck = [], []
    for num, _d, xls in trials:
        rec = load_crashsoft_xls(xls)
        y = gyro_target(rec)
        if y is None:
            continue
        head_peak = np.linalg.norm(cfc_filter(zero_pre_trigger(channels(rec, HEAD_ACC), rec["time"]),
                                              1.0 / float(np.median(np.diff(rec["time"]))), 1000), axis=1).max() / G0
        if head_peak < FALL_THRESHOLD_G:
            continue
        d = fusion_inputs(rec)
        n = min(len(d["X"]), len(y))
        samples.append((num, d["X"][:n], y[:n]))
        d["gyro"] = to_model_rate(rec, HEAD_GYRO)
        neck.append(d)
    if samples:
        model.fit(samples)
        model.W_neck = fit_neck(neck)
        print(f"Angular-velocity model (regression + neck fusion) trained on gyro fall trials: "
              f"{_ranges(model.trained_on)}")
    else:
        print("No 3-axis gyro fall trials found: estimated trials use gravity-tilt only.")
    return model


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--trials", type=int, nargs="*", help="trial numbers (default: all)")
    p.add_argument("--skip-set1", action="store_true", help="only make the head & neck injury figures")
    args = p.parse_args()

    all_trials = find_trials()
    todo = [x for x in all_trials if not args.trials or x[0] in args.trials]
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    model = train_omega_model(all_trials)

    # y-limits of the injury figure, shared by all fall trials / all non-fall trials
    ranges = load_ranges(all_trials, model)
    ylims = group_ylims([ranges[d.name] for _n, d, _x in all_trials])
    for fall, (lims, n) in sorted(ylims.items(), reverse=True):
        print(f"Y-limits ({'falls' if fall else 'no falls'}, {n} trials): "
              + ", ".join(f"[{lo:.4g}, {hi:.4g}]" for lo, hi in lims))

    rows = []
    if METRICS_CSV.exists():
        with open(METRICS_CSV, newline="", encoding="utf-8") as f:
            rows = [row for row in csv.DictReader(f) if int(row["trial"]) not in {x[0] for x in todo}]
    new_rows = []
    triggers = trigger_types()

    for num, trial_dir, xls in todo:
        name = trial_dir.name
        suffix = "  [dummy file marked INVALID]" if "invalid" in xls.name.lower() else ""
        print(f"\n=== {name} ({xls.name})")
        rec = load_crashsoft_xls(xls)
        r = analyse(rec, model)
        r["zero_may_include_motion"] = triggers.get(num) == "software" and pre_trigger_motion(rec)
        if r["zero_may_include_motion"]:
            print("   [flag] software trigger, dummy probably moving at record start: "
                  "pre-trigger zero may include motion")
        shift = None
        if not args.skip_set1:
            try:
                shift = make_set1(trial_dir, xls, to_dummydata(rec), r, OUT_DIR / f"{name}_sync_head_neck.png", suffix)
                print(f"   saved {name}_sync_head_neck.png")
            except Exception as e:  # keep going with the other trials
                print(f"   [warn] multi-sensor figure failed: {e!r}")
        ranges[name] = _range_entry(xls, r)
        lims, n_grp = ylims.get(r["is_fall"], (None, 0))
        note = (f"Left-column y-axes are the same for all {n_grp} {'fall' if r['is_fall'] else 'no-fall'} trials "
                f"(head peak {'≥' if r['is_fall'] else '<'} {FALL_THRESHOLD_G:g} g); upper and lower neck share one "
                "force and one moment scale. Zoom column: y-axes follow the data." if lims else "")
        make_set2(name, r, shift, OUT_DIR / f"{name}_head_neck_injury.png", suffix, lims, note)
        print(f"   saved {name}_head_neck_injury.png")
        h, t1, t2 = r["hic"]
        fmt = lambda pk, nd: None if pk is None else round(pk[0], nd)  # noqa: E731
        print(f"   HIC15={h:.1f}  peak|a|={r['peak_head'][0]:.1f} g  peak|alpha|={fmt(r['peak_alpha'], 0)} rad/s^2  "
              f"pre-impact peak|w|={fmt(r['peak_omega_pre'], 2)} rad/s  "
              f"Nij={r['nij']['value']:.3f} ({r['nij']['mode']})  omega: {r['omega_source']}")
        new_rows.append(dict(trial=num, folder=name, dummy_file=xls.name, fall=int(r["is_fall"]),
                         peak_head_acc_g=round(r["peak_head"][0], 2), hic15=round(h, 2),
                         hic15_t1_s=round(t1, 5), hic15_t2_s=round(t2, 5),
                         # whole-record ω / α peaks: measured gyro only (estimates stay in the figures)
                         omega_measured=int(r["omega_measured"]),
                         peak_head_omega_rad_s=fmt(r["peak_omega"], 3) if r["omega_measured"] else None,
                         peak_head_omega_pre_impact_rad_s=fmt(r["peak_omega_pre"], 3),
                         t_first_impact_s=None if r["t_first_impact"] is None else round(r["t_first_impact"], 4),
                         peak_head_alpha_rad_s2=fmt(r["peak_alpha"], 1) if r["omega_measured"] else None,
                         omega_source=r["omega_source"], nij=round(r["nij"]["value"], 4), nij_mode=r["nij"]["mode"],
                         peak_upper_neck_F_N=round(float(r["un_Fres"].max()), 1),
                         peak_lower_neck_F_N=round(float(r["ln_Fres"].max()), 1),
                         t0_shift_s=None if shift is None else round(shift, 4),
                         pre_trigger_zero_may_include_motion=int(r["zero_may_include_motion"])))

    save_ranges(ranges)
    rows = sorted(rows + new_rows, key=lambda d: int(d["trial"]))
    # column order of a freshly analysed row; rows kept from an older CSV may lack new columns
    fields = list(dict.fromkeys(k for row in new_rows + rows for k in row))
    with open(METRICS_CSV, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, restval="")
        w.writeheader()
        w.writerows(rows)
    print(f"\nMetrics: {METRICS_CSV}")


if __name__ == "__main__":
    main()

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
PROJECT_ROOT = Path(__file__).resolve().parent.parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from helpers.crashsoft_loader import load_crashsoft, group_triaxial, convert_excel_to_csv
from helpers.pressure_loader import load_pressure_recording

BROKEN_DUMMY_SENSORS = ("A496271",)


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


def radar_downward_fall_energy(
    frames,
    range_res_m=None,
    max_speed_m_s=4.0,
    rmin_m=1.2,
    rmax_m=2.5,
    vmin_m_s=0.4,
    vmax_m_s=3.5,
):
    """
    frames: (n_frames, n_rx, n_chirps, n_samples)
    Computes 2D Range-Doppler power restricted to downward radial velocities (+v, moving
    away from the ceiling sensor toward the floor) in the bed-to-floor range zone [rmin_m, rmax_m].
    Rejects horizontal UR10e robot arm motion and isolates true falling motion.
    """
    n_frames, n_rx, n_chirps, n_samples = frames.shape
    n_bins = n_samples // 2
    r_win = np.hanning(n_samples).astype(np.float32)
    d_win = np.hanning(n_chirps).astype(np.float32)[None, :, None]

    if range_res_m:
        ranges = np.arange(n_bins) * float(range_res_m)
        r_mask = (ranges >= rmin_m) & (ranges <= (rmax_m or ranges[-1]))
        if not np.any(r_mask):
            r_mask = np.ones(n_bins, dtype=bool)
    else:
        r_mask = np.ones(n_bins, dtype=bool)

    n_dop = 2 * n_chirps
    vels = np.linspace(-float(max_speed_m_s), float(max_speed_m_s), n_dop, endpoint=False)
    v_mask = (vels >= vmin_m_s) & (vels <= vmax_m_s)
    if not np.any(v_mask):
        v_mask = vels > 0.0

    energy = np.zeros(n_frames, dtype=np.float64)
    for i in range(n_frames):
        x = frames[i].astype(np.float32)
        x = x - x.mean(axis=-1, keepdims=True)
        rp = np.fft.rfft(x * r_win, axis=-1)[..., :n_bins]
        rp = rp - rp.mean(axis=1, keepdims=True)
        rd = np.fft.fftshift(np.fft.fft(rp * d_win, n=n_dop, axis=1), axes=1)
        rd_pow = np.sum(np.abs(rd) ** 2, axis=0)
        energy[i] = float(np.sum(rd_pow[np.ix_(v_mask, r_mask)]))
    return energy


# ---------------------------------------------------------------------------
# Dummy side
# ---------------------------------------------------------------------------
def _healthy_dummy_data(dummy):
    keep = [
        i for i, n in enumerate(dummy.names)
        if not any(b in n for b in BROKEN_DUMMY_SENSORS)
    ]
    return dummy.data_g[keep] if keep else dummy.data_g


def dummy_activity(dummy, window_s, baseline_s=0.3):
    """
    Deviation of healthy accelerometer channels from their resting value, combined over
    channels, then moving-RMS over 'window_s' (= radar frame period).
    Returns (t, activity) decimated to ~1 kHz.
    """
    t, a = dummy.time_s, _healthy_dummy_data(dummy)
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


def detect_dummy_motion_onset_s(t_d_act, d_act, min_sustain_s=0.02):
    """
    Detect the first sustained motion onset on the dummy accelerometer activity curve
    (1 kHz moving-RMS in g). Uses the pre-trigger / initial rest window for noise floor.
    Returns onset time in CrashSoft t_dummy [s], or None if no clear motion is found.
    """
    if len(t_d_act) < 30:
        return None
    # Prefer pre-trigger buffer (t < 0) if available, else first 0.08 s
    pre = t_d_act < 0.0
    if np.count_nonzero(pre) < 20:
        pre = t_d_act <= (t_d_act[0] + 0.08)
    med = float(np.median(d_act[pre]))
    mad = float(np.median(np.abs(d_act[pre] - med))) * 1.4826 + 1e-6
    hi_th = max(med + 10.0 * mad, 0.03)
    lo_th = max(med + 4.0 * mad, 0.01)

    dt = float(np.median(np.diff(t_d_act)))
    n_sustain = max(3, int(round(min_sustain_s / dt))) if dt > 0 else 20

    # Search only after t >= 0.0 (ignore pre-trigger buffer artifacts)
    start_i = int(np.searchsorted(t_d_act, 0.0))
    above = d_act[start_i:] > hi_th
    if len(above) < n_sustain:
        return None
    # Rolling sum to find first run of n_sustain consecutive samples > hi_th
    csum = np.concatenate([[0], np.cumsum(above.astype(np.int32))])
    runs = np.nonzero((csum[n_sustain:] - csum[:-n_sustain]) == n_sustain)[0]
    if len(runs) == 0:
        return None
    idx = start_i + int(runs[0])
    # Walk back to where signal first leaves the lower threshold
    while idx > start_i and d_act[idx - 1] > lo_th:
        idx -= 1
    return float(t_d_act[idx])


# --- Contact-onset sync (same for hardware and software triggers) ------------------------
# The dummy's motion onset (CrashSoft clock) is matched to the pressure-mat unloading onset
# (laptop clock, mat is co-triggered).  MAT_ONSET_DELAY_S = median delay between the two,
# calibrated on the 33 falls whose floor impact locks the clocks independently (trials 12-60,
# both trigger types).  Calibrating on hardware trials and testing on software trials (and the
# reverse) gives a bias of 6 ms.
MAT_ONSET_DELAY_S = 0.733
CROSSCHECK_TOL_S = 0.25          # flag a trial when the floor-impact lock disagrees by more
ONSET_BASELINE_S = 0.04          # quiet reference at the start of the CrashSoft file


def detect_dummy_motion_onset_v2(dummy, k=6.0, sustain_s=0.010):
    """
    Motion onset of the dummy from its healthy accelerometer channels.

    Searches the WHOLE record including the pre-trigger buffer: with the hardware switch the
    dummy is already moving ~10-55 ms before the trigger fires.  The first ONSET_BASELINE_S of
    the file is the rest reference; noise per channel = max(std in that reference, 10th
    percentile of 40 ms-window std over the record).  Onset = first time any channel stays
    more than k noise units from rest for sustain_s, walked back to k/2.

    Returns dict(onset_s, moving_at_start, start_ratio).  moving_at_start is True when the
    dummy was probably already moving when the file starts (late software click): the onset
    may then be earlier than the record.
    """
    acc = _healthy_dummy_data(dummy).T
    t = dummy.time_s
    fs = dummy.fs_hz
    st = max(1, int(round(fs / 1000.0)))
    n = len(t) // st
    y = acc[: n * st].reshape(n, st, -1).mean(axis=1)          # 1 kHz block means
    tt = t[: n * st : st]
    w = 5                                                       # 5 ms trailing mean
    c = np.cumsum(np.vstack([np.zeros((1, y.shape[1])), y]), axis=0)
    y = (c[w:] - c[:-w]) / w
    tt = tt[w - 1 :]
    nb = int(round(ONSET_BASELINE_S * 1000.0))
    if len(tt) < 4 * nb:
        return dict(onset_s=None, moving_at_start=False, start_ratio=None)
    base = y[:nb].mean(axis=0)
    m = len(tt) // nb
    q = np.percentile(y[: m * nb].reshape(m, nb, -1).std(axis=1), 10, axis=0) + 1e-9
    sb = y[:nb].std(axis=0)
    z = (np.abs(y - base) / np.maximum(sb, q)).max(axis=1)
    ns = max(3, int(round(sustain_s * 1000.0)))
    cc = np.concatenate([[0], np.cumsum(z > k)])
    runs = np.nonzero(cc[ns:] - cc[:-ns] == ns)[0]
    runs = runs[runs >= nb]
    ratio = float(np.max(sb / q))
    if not len(runs):
        return dict(onset_s=None, moving_at_start=ratio > 8.0, start_ratio=ratio)
    i = int(runs[0])
    while i > nb and z[i - 1] > k / 2.0:
        i -= 1
    onset = float(tt[i])
    moving = ratio > 8.0 and onset < float(tt[0]) + 0.055
    return dict(onset_s=onset, moving_at_start=bool(moving), start_ratio=ratio)


def zscore_log(x):
    y = np.log1p(x / (np.median(x) + 1e-12))
    return (y - y.mean()) / (y.std() + 1e-12)


def smooth_imu_signal(sig):
    """Remove 12.5 Hz Nyquist sawtooth ripple and stationary sensor noise floor."""
    if len(sig) < 5:
        return sig
    from scipy.signal import medfilt
    # [0.25, 0.5, 0.25] binomial kernel has an exact zero at the 2-sample sawtooth frequency
    s = np.convolve(np.pad(sig, (1, 1), mode="edge"), [0.25, 0.5, 0.25], mode="valid")
    s = medfilt(s, kernel_size=3)
    floor = float(np.percentile(s, 20.0))
    return np.maximum(0.0, s - floor)


def filter_dummy_triax_for_plot(triax_arr, fs_hz):
    """
    Zero-phase 20 Hz Butterworth low-pass filter for the low-g (<2 g) leaning/squat
    region while preserving the unattenuated 20 kHz floor-impact peaks (>5 g).
    """
    from scipy.signal import butter, filtfilt
    out = np.zeros_like(triax_arr, dtype=np.float64)
    nyq = 0.5 * fs_hz
    b, a = butter(4, min(20.0 / nyq, 0.95), btype="low")
    for k in range(triax_arr.shape[0]):
        v = triax_arr[k].astype(np.float64)
        v_lo = np.maximum(0.0, filtfilt(b, a, v))
        # Subtract tiny ADC quantization floor (~0.015 g) measured in initial rest
        rest_floor = float(np.median(v_lo[:min(1000, len(v_lo))]))
        v_lo = np.maximum(0.0, v_lo - min(rest_floor, 0.025))
        w = np.clip((v - 2.0) / 3.0, 0.0, 1.0)
        out[k] = w * v + (1.0 - w) * v_lo
    return out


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


def estimate_force_guided_xcorr_offset(
    t_r,
    radar_E,
    radar_down_E,
    dummy,
    t_dummy_impact,
    peak_dummy_g,
    force_contact_s,
    robot_move_s=None,
    pressure=None,
    pressure_offset=None,
    search_before_s=4.5,
    search_after_s=2.5,
    step_s=0.005,
):
    """
    Estimate CrashSoft T0 in radar time (t_radar = t_dummy + offset_s) using
    multi-sensor cross-correlation inside a window around GSV force/moment onset
    [force_contact_s - search_before_s, force_contact_s + search_after_s], without
    requiring a manual PUSH_START keypress or snapping T0 directly to force_contact_s.

    Works uniformly for early software triggers, late software triggers, and
    hardware back-contact triggers across both fall and non-fall trials.
    """
    acc_full = _healthy_dummy_data(dummy)
    t_full = dummy.time_s
    fs = dummy.fs_hz

    dec = max(1, int(round(fs / 1000.0)))
    t_d = t_full[::dec]
    acc = acc_full[:, ::dec]
    fs_d = 1.0 / float(np.median(np.diff(t_d)))

    # Edge-padded 50 ms smoothing to suppress 1-LSB ADC quantization chatter
    w50 = max(3, int(round(0.05 * fs_d)) | 1)
    pad50 = w50 // 2
    ker50 = np.ones(w50, dtype=np.float64) / float(w50)
    sm = np.vstack([
        np.convolve(np.pad(acc[k], (pad50, pad50), mode="edge"), ker50, mode="valid")
        for k in range(acc.shape[0])
    ])

    # 1. Dynamic dummy activity: |da/dt| (100 ms span) + high-frequency RMS.
    #    Returns to zero whenever the dummy stops moving (unlike static gravity tilt).
    span = max(2, int(round(0.10 * fs_d)))
    half = span // 2
    dadt = np.linalg.norm(sm[:, span:] - sm[:, :-span], axis=0) / (span / fs_d)
    hf = np.linalg.norm(acc - sm, axis=0)
    hf_sm = np.convolve(np.pad(hf, (pad50, pad50), mode="edge"), ker50, mode="valid")[half : len(t_d) - half]
    t_dyn = t_d[half : len(t_d) - half]
    d_dyn = dadt + 4.0 * hf_sm

    if peak_dummy_g >= 7.0:
        if t_dummy_impact >= 7.5:
            ref_m = t_dyn < 7.0
            cap = float(np.percentile(d_dyn[ref_m], 99.0)) * 1.5 if np.any(ref_m) else 5.0
        else:
            ref_m = t_dyn < max(0.5, t_dummy_impact - 0.08)
            cap = float(np.percentile(d_dyn[ref_m], 99.0)) * 3.5 if np.any(ref_m) else 10.0
        d_dyn_clip = np.minimum(d_dyn, cap)
    else:
        d_dyn_clip = d_dyn

    # 2. Cumulative dummy tilt from initial rest (matches mattress cumulative weight unloading)
    n_init = max(5, int(round(0.08 * fs_d)))
    dev_tilt = np.linalg.norm(sm - np.median(sm[:, :n_init], axis=1, keepdims=True), axis=0)
    if peak_dummy_g >= 7.0 and t_dummy_impact >= 7.5:
        idx_cut = int(np.searchsorted(t_d, t_dummy_impact - 0.15))
        if idx_cut > 10:
            dev_tilt = np.where(np.arange(len(t_d)) < idx_cut, dev_tilt, dev_tilt[idx_cut])
    dev_tilt = np.minimum(dev_tilt, 1.8)
    ztilt = (dev_tilt - np.mean(dev_tilt)) / (np.std(dev_tilt) + 1e-9)

    zr = zscore_log(radar_E)
    has_radar_fall_burst = (
        float(np.max(radar_down_E)) > 12.0 * float(np.median(radar_down_E) + 1e-6)
        and float(np.max(radar_down_E)) > 10.0
    )
    zdn = zscore_log(radar_down_E)
    zd = zscore_log(d_dyn_clip)

    has_p = (pressure is not None) and (pressure_offset is not None) and (len(pressure.time_s) >= 10)
    zunl = None
    if has_p:
        zp = zscore_log(pressure.activity)
        tp_radar = pressure.time_s + float(pressure_offset)
        unload_curve = np.maximum(0.0, float(pressure.total_load[0]) - pressure.total_load)
        if np.std(unload_curve) > 1.0:
            zunl = (unload_curve - np.mean(unload_curve)) / (np.std(unload_curve) + 1e-9)

    lo_lag = float(force_contact_s) - search_before_s
    hi_lag = float(force_contact_s) + search_after_s
    lags = np.arange(lo_lag, hi_lag + step_s * 0.5, step_s)
    scores = np.full(len(lags), np.nan, dtype=np.float64)

    for i, lag in enumerate(lags):
        qr = t_r - lag
        vr = (qr >= t_dyn[0]) & (qr <= t_dyn[-1])
        if np.count_nonzero(vr) < 60:
            continue
        di_r = np.interp(qr[vr], t_dyn, zd)
        if np.std(di_r) < 1e-6:
            continue
        c_r = float(np.corrcoef(zr[vr], di_r)[0, 1])
        c_dn = float(np.corrcoef(zdn[vr], di_r)[0, 1]) if has_radar_fall_burst else c_r

        if has_p:
            qp = tp_radar - lag
            vp = (qp >= t_dyn[0]) & (qp <= t_dyn[-1])
            if np.count_nonzero(vp) >= 35:
                di_p = np.interp(qp[vp], t_dyn, zd)
                c_p = float(np.corrcoef(zp[vp], di_p)[0, 1]) if np.std(di_p) > 1e-6 else 0.0
                if zunl is not None:
                    ti_p = np.interp(qp[vp], t_d, ztilt)
                    c_u = float(np.corrcoef(zunl[vp], ti_p)[0, 1]) if np.std(ti_p) > 1e-6 else 0.0
                else:
                    c_u = c_p
                scores[i] = 0.25 * c_r + 0.20 * c_dn + 0.30 * c_p + 0.25 * c_u
                continue
        scores[i] = 0.55 * c_r + 0.45 * c_dn

    if np.all(np.isnan(scores)):
        return float(force_contact_s), 0.0, float(force_contact_s), False, lags, scores

    best_idx = int(np.nanargmax(scores))
    xc_offset = float(lags[best_idx])
    xc_score = float(scores[best_idx])

    # Fine lock using the FIRST floor-impact strike when a fall crash occurs inside the radar window
    refined_offset = xc_offset
    impact_refined = False
    first_imp_mask = np.max(np.abs(acc_full), axis=0) >= max(7.0, 0.35 * peak_dummy_g)
    t_first_impact = float(t_full[int(np.argmax(first_imp_mask))]) if np.any(first_imp_mask) else t_dummy_impact
    est_imp_radar = xc_offset + t_first_impact
    if peak_dummy_g >= 7.0 and has_radar_fall_burst and (est_imp_radar <= float(t_r[-1]) + 0.35):
        p_exit_radar = None
        if has_p and pressure.events.get("bed_exit_complete_s") is not None:
            cand_exit = float(pressure.events["bed_exit_complete_s"]) + float(pressure_offset)
            if cand_exit < float(t_r[-1]) - 0.5:
                p_exit_radar = cand_exit
        t_min_search = max((robot_move_s or force_contact_s) + 1.0, est_imp_radar - 0.85)
        t_max_search = min(
            float(t_r[-1]),
            est_imp_radar + 0.85,
            (p_exit_radar + 0.50) if p_exit_radar is not None else float(t_r[-1]),
        )
        m_dn = (t_r >= t_min_search) & (t_r <= t_max_search)
        if np.any(m_dn) and float(np.max(radar_down_E[m_dn])) > 10.0:
            win_idx = np.nonzero(m_dn)[0]
            pk_val = float(np.max(radar_down_E[win_idx]))
            # First prominent downward-velocity peak (>=60% of window max) marks free-fall just before 1st impact
            prom = win_idx[radar_down_E[win_idx] >= 0.60 * pk_val]
            idx_pk = int(prom[0]) if len(prom) else int(win_idx[int(np.argmax(radar_down_E[win_idx]))])
            t_r_imp = float(t_r[idx_pk]) + 0.05
            imp_offset = t_r_imp - t_first_impact
            if abs(imp_offset - xc_offset) <= 0.75:
                refined_offset = float(imp_offset)
                impact_refined = True

    return refined_offset, xc_score, xc_offset, impact_refined, lags, scores


def detect_force_contact_radar_s(trial_dir, meta):
    """
    Detect the exact physical robot-to-dummy contact instant on the radar master clock
    using the co-recorded UR10e EE pose + GSV-86 6-axis force CSVs (from record_all_sensors.py).
    Returns (t_contact_radar_s, t_move_radar_s) or (None, None) if unavailable.
    """
    import csv as _csv

    force_dir = None
    if trial_dir is not None:
        cand = Path(trial_dir) / "force"
        force_dir = cand if cand.is_dir() else Path(trial_dir)

    ee_meta = meta.get("ee_pose_recording") or {}
    gsv_meta = meta.get("gsv_force_recording") or {}
    ee_start = float(ee_meta.get("started_radar_elapsed_s") or 0.0)
    gsv_start = float(gsv_meta.get("started_radar_elapsed_s") or 0.0)

    ee_proc = None
    gsv_raw = None
    gsv_proc = None
    if force_dir and force_dir.is_dir():
        ee_cands = sorted(force_dir.glob("ee_pose*processed*.csv"))
        if ee_cands:
            ee_proc = ee_cands[-1]
        gsv_raw_cands = sorted(p for p in force_dir.glob("gsv_six_axis_*.csv") if "processed" not in p.name and "cleaned" not in p.name)
        if gsv_raw_cands:
            gsv_raw = gsv_raw_cands[-1]
        gsv_proc_cands = sorted(force_dir.glob("gsv_six_axis*processed*.csv"))
        if gsv_proc_cands:
            gsv_proc = gsv_proc_cands[-1]

    if gsv_raw is None and gsv_proc is None:
        return None, None, None

    # Determine when the UR10e arm actually starts moving in radar time
    t_move_radar = None
    if ee_proc is not None and ee_proc.exists():
        try:
            with ee_proc.open("r", newline="", encoding="utf-8") as f:
                rows = list(_csv.DictReader(f))
            if rows:
                x0 = float(rows[0]["x"])
                for r in rows:
                    if abs(float(r["x"]) - x0) > 2.0:
                        t_move_radar = float(r["stamp_sec"]) + ee_start
                        break
        except Exception:
            t_move_radar = None

    # Load GSV 6-axis force & moment in radar time (raw host_time_sec is already on radar master clock if t[0] >= 0.1s)
    gsv_path = gsv_raw if (gsv_raw is not None and gsv_raw.exists()) else gsv_proc
    try:
        with gsv_path.open("r", newline="", encoding="utf-8") as f:
            rows = list(_csv.DictReader(f))
        if len(rows) < 10:
            return None, t_move_radar, None
        t = np.array([float(r["host_time_sec"]) for r in rows], dtype=np.float64)
        if gsv_path == gsv_proc or t[0] < 0.05:
            t = t + gsv_start
        ch = np.array(
            [[float(r[f"ch{k}"]) for k in range(1, 7)] for r in rows],
            dtype=np.float64,
        )
    except Exception:
        return None, t_move_radar, None

    if t_move_radar is None:
        t_move_radar = float(t[0]) + 0.5

    # Pre-motion resting baseline right before robot starts moving
    pre = (t >= t_move_radar - 0.4) & (t <= t_move_radar)
    if np.sum(pre) < 3:
        pre = t <= t_move_radar
    if np.sum(pre) < 3:
        pre = np.arange(len(t)) < min(15, len(t))

    base = np.median(ch[pre], axis=0)
    d_ch = ch - base
    fmag = np.linalg.norm(d_ch[:, :3], axis=1)
    tmag = np.linalg.norm(d_ch[:, 3:6], axis=1)

    f_med = float(np.median(fmag[pre]))
    f_mad = float(np.median(np.abs(fmag[pre] - f_med))) * 1.4826 + 0.1
    m_med = float(np.median(tmag[pre]))
    m_mad = float(np.median(np.abs(tmag[pre] - m_med))) * 1.4826 + 0.01

    # Prepare low-pass filtered 6-axis curves for plotting (mask extreme serial saturation glitches)
    d_ch_plot = np.copy(d_ch)
    f_glitch = np.any(np.abs(d_ch_plot[:, :3]) > 250.0, axis=1)
    m_glitch = np.any(np.abs(d_ch_plot[:, 3:6]) > 50.0, axis=1)
    glitch_mask = f_glitch | m_glitch
    if np.any(glitch_mask) and not np.all(glitch_mask):
        good = ~glitch_mask
        for k in range(6):
            d_ch_plot[:, k] = np.interp(t, t[good], d_ch_plot[good, k])
    try:
        from scipy.signal import butter, filtfilt
        dt_med = float(np.median(np.diff(t)))
        fs_gsv = 1.0 / dt_med if dt_med > 0 else 50.0
        if fs_gsv > 6.0 and len(t) > 12:
            b, a = butter(2, 2.5 / (0.5 * fs_gsv), btype="low")
            for k in range(6):
                d_ch_plot[:, k] = filtfilt(b, a, d_ch_plot[:, k])
    except Exception:
        pass

    def _first_onset(tw_arr, mag_arr, hi_th, lo_th):
        for i in range(len(mag_arr) - 2):
            if mag_arr[i] > hi_th and mag_arr[i + 1] > hi_th and mag_arr[i + 2] > hi_th:
                j = i
                while j > 0 and mag_arr[j - 1] > lo_th:
                    j -= 1
                return float(tw_arr[j])
        return None

    win = (t >= t_move_radar) & (t <= t_move_radar + 1.5)
    tw = t[win]
    t_f_contact = _first_onset(tw, fmag[win], max(5.0, 8.0 * f_mad), max(2.0, 4.0 * f_mad)) if len(tw) >= 3 else None
    t_m_contact = _first_onset(tw, tmag[win], max(0.25, 8.0 * m_mad), max(0.10, 4.0 * m_mad)) if len(tw) >= 3 else None

    cands = [(tc, src) for tc, src in ((t_f_contact, "force"), (t_m_contact, "moment")) if tc is not None]
    if cands:
        t_contact, contact_src = min(cands, key=lambda x: x[0])
    else:
        t_contact, contact_src = None, None

    force_data = {
        "t_radar_s": t,
        "d_ch": d_ch_plot,
        "has_glitch_clipped": bool(np.any(glitch_mask)),
        "contact_source": contact_src,
        "t_force_contact_s": t_f_contact,
        "t_moment_contact_s": t_m_contact,
    }
    return t_contact, t_move_radar, force_data


def estimate_human_reaction_delay(pressure, dummy, t_dummy_impact, p_push_time_s=0.0, max_delay_s=0.50):
    """
    Estimate the operator's visual reaction delay (delay_s in [0, max_delay_s])
    between the physical back contact trigger on the dummy (t_dummy = 0) and the
    operator pressing `p` (PUSH_START, located at `p_push_time_s` in pressure time).

    Uses On-Bed Cross-Correlation between the dummy's pre-impact motion activity
    and the pressure mat's unloading + IMU activity:
        t_pressure - p_push_time_s = t_dummy - delay_s
    """
    t_bed_max = min(float(dummy.time_s[-1]), max(1.0, t_dummy_impact - 0.45))
    t_d_bed, d_bed = dummy_activity(dummy, window_s=0.10)
    mask_bed = (t_d_bed >= 0.0) & (t_d_bed <= t_bed_max)
    if np.sum(mask_bed) < 20 or len(pressure.time_s) < 5:
        return 0.0, 0.0

    t_b = t_d_bed[mask_bed]
    d_b = d_bed[mask_bed]
    if np.std(d_b) < 1e-12:
        return 0.0, 0.0

    delays = np.arange(0.0, max_delay_s + 0.002, 0.002)
    best_delay = 0.0
    best_r = -np.inf
    tp = pressure.time_s
    pa = pressure.activity

    for delay in delays:
        tq = p_push_time_s + t_b - delay
        valid = (tq >= tp[0]) & (tq <= tp[-1])
        if np.sum(valid) < 10:
            continue
        p_interp = np.interp(tq[valid], tp, pa)
        d_sub = d_b[valid]
        if np.std(p_interp) < 1e-9 or np.std(d_sub) < 1e-9:
            continue
        r = float(np.corrcoef(d_sub, p_interp)[0, 1])
        if not np.isnan(r) and r > best_r:
            best_r = r
            best_delay = float(delay)

    if best_r == -np.inf:
        return 0.0, 0.0
    return best_delay, best_r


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
    """Find the latest pressure recording in recordings/mat_recordings/ (preferring fall trials)."""
    rec_dir = PROJECT_ROOT / "recordings" / "mat_recordings"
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
    p.add_argument("--radar", default=None, help="radar .npz (default: latest fall trial in recordings/radar_recordings/)")
    p.add_argument("--dummy", default=None, help="ISO-MME test folder / .mme file, or CSV/XLS export (default: latest in recordings/dummy_recording/)")
    p.add_argument("--pressure", default=None, help="pressure mat bed_recording_*.csv (default: latest fall trial in recordings/mat_recordings/)")
    p.add_argument("--no-pressure", action="store_true", help="skip pressure sensor synchronization")
    p.add_argument("--channels", default=None, help="regex to select dummy channels, e.g. 'HEAD|CHST|PELV'")
    p.add_argument("--unit", default="g", help="CSV only: unit of accel columns (g or m/s^2)")
    p.add_argument("--csv-sep", default=None)
    p.add_argument("--csv-decimal", default=None)
    p.add_argument("--csv-time-scale", type=float, default=1.0, help="CSV only: 1e-3 if time is in ms")
    p.add_argument("--trial-dir", default=None, help="per-trial recording directory (e.g. recordings/20261127_161556); auto-discovers radar/, mat/, dummy/ and defaults output to synchronization/<trial_id>/")
    p.add_argument("--offset", type=float, default=None, help="skip estimation, use this radar-dummy offset [s]")
    p.add_argument("--pressure-offset", type=float, default=None, help="skip estimation, use this radar-pressure offset [s]")
    p.add_argument("--dummy-tap-s", type=float, default=None, help="manual time of sync tap in CrashSoft time [s]")
    p.add_argument("--search-s", type=float, default=1.0, help="+/- search window around coarse offset [s]")
    p.add_argument("--rmin", type=float, default=0.3, help="radar: min range for motion energy [m]")
    p.add_argument("--rmax", type=float, default=None, help="radar: max range for motion energy [m]")
    p.add_argument("-o", "--outdir", default=None, help="directory to save *_synced.npz, *_sync.json, and *_sync.png (default: synchronization/<trial_id>/ when --trial-dir is set, else synchronization/synced_recordings/)")
    p.add_argument(
        "--time-ref",
        choices=["dummy", "radar"],
        default="dummy",
        help="Reference clock for plots: 'dummy' (T0=0s at back contact trigger) or 'radar' (0s at radar start)",
    )
    p.add_argument(
        "--no-delay-comp",
        action="store_true",
        help="Plot without on-bed cross-correlation / human reaction delay compensation (saves *_sync_no_delay.png)",
    )
    p.add_argument("--no-contact-sync", action="store_true",
                   help="use the previous force-guided xcorr / floor-impact sync instead of the contact-onset sync")
    p.add_argument("--no-plot", action="store_true", help="skip generating plots")
    p.add_argument("--no-show", action="store_true", help="save plot to file without opening interactive window")
    args = p.parse_args()

    trial_dir = None
    if args.trial_dir:
        trial_dir = Path(args.trial_dir)
        if not trial_dir.is_absolute():
            trial_dir = PROJECT_ROOT / trial_dir
        if not trial_dir.exists():
            raise FileNotFoundError(f"Trial directory not found: {trial_dir}")
        if args.outdir is None:
            args.outdir = str(PROJECT_ROOT / "synchronization" / trial_dir.name)
    elif args.outdir is None:
        args.outdir = "synchronization/synced_recordings"

    radar_search_dir = (
        (trial_dir / "radar") if (trial_dir and (trial_dir / "radar").is_dir())
        else (trial_dir if trial_dir else (PROJECT_ROOT / "recordings" / "radar_recordings"))
    )
    radar_candidates = sorted([
        f for f in glob.glob(os.path.join(str(radar_search_dir), "*.npz"))
        if not f.endswith("_synced.npz")
    ])
    if args.radar:
        radar_path = args.radar
        if not os.path.exists(radar_path):
            if os.path.exists(os.path.join(PROJECT_ROOT, radar_path)):
                radar_path = str(PROJECT_ROOT / radar_path)
            elif os.path.exists(os.path.join(str(radar_search_dir), radar_path)):
                radar_path = str(radar_search_dir / radar_path)
    else:
        if not radar_candidates:
            raise FileNotFoundError(f"No raw radar trial .npz files found in {radar_search_dir}")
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
        if not os.path.exists(dummy_path):
            if os.path.exists(os.path.join(PROJECT_ROOT, dummy_path)):
                dummy_path = str(PROJECT_ROOT / dummy_path)
            elif os.path.exists(os.path.join(PROJECT_ROOT, "recordings", "dummy_recording", dummy_path)):
                dummy_path = str(PROJECT_ROOT / "recordings" / "dummy_recording" / dummy_path)
        if dummy_path.lower().endswith((".xls", ".xlsx")):
            csv_equiv = os.path.splitext(dummy_path)[0] + ".csv"
            if not os.path.exists(csv_equiv) or os.path.getmtime(csv_equiv) < os.path.getmtime(dummy_path):
                print(f"Converting '{os.path.basename(dummy_path)}' -> '{os.path.basename(csv_equiv)}'...")
                convert_excel_to_csv(dummy_path, csv_equiv)
            dummy_path = csv_equiv
    else:
        dummy_dir = str(
            (trial_dir / "dummy") if (trial_dir and (trial_dir / "dummy").is_dir())
            else (trial_dir if trial_dir else (PROJECT_ROOT / "recordings" / "dummy_recording"))
        )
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
            raise FileNotFoundError(f"No dummy .csv recording files found in {dummy_dir}")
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
                elif os.path.exists(os.path.join(PROJECT_ROOT, "recordings", "mat_recordings", pressure_path)):
                    pressure_path = str(PROJECT_ROOT / "recordings" / "mat_recordings" / pressure_path)
        elif trial_dir is not None:
            mat_search_dir = (trial_dir / "mat") if (trial_dir / "mat").is_dir() else trial_dir
            mat_cands = sorted([
                f for f in glob.glob(os.path.join(str(mat_search_dir), "bed_recording_*.csv"))
                if not f.endswith("_imu.csv")
            ])
            if mat_cands:
                pressure_path = mat_cands[-1]
        elif linked_p_meta.get("frame_csv"):
            cand_p = linked_p_meta["frame_csv"]
            if os.path.exists(cand_p):
                pressure_path = cand_p
            elif os.path.exists(os.path.join(PROJECT_ROOT, cand_p)):
                pressure_path = str(PROJECT_ROOT / cand_p)
            else:
                relocated_p = PROJECT_ROOT / "recordings" / "mat_recordings" / os.path.basename(cand_p)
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
    max_speed = meta.get("actual_metrics", {}).get("max_speed_m_s", 4.0)
    radar_down_E = radar_downward_fall_energy(frames, rng_res, max_speed, rmin_m=1.2, rmax_m=rmax or 2.5)
    t_d_act, d_act = dummy_activity(dummy, frame_T)

    # Detect if dummy recording has a floor-impact shock (>=7g) after >1.5s of push/tipping
    healthy_dummy_g = _healthy_dummy_data(dummy)
    dummy_peak_per_sample = np.max(np.abs(healthy_dummy_g), axis=0)
    impact_sample_idx = int(np.argmax(dummy_peak_per_sample))
    t_dummy_impact = float(dummy.time_s[impact_sample_idx])
    peak_dummy_g = float(dummy_peak_per_sample[impact_sample_idx])
    has_long_push_to_impact = (t_dummy_impact > 1.5) and (peak_dummy_g >= 7.0)
    has_radar_fall_burst = (
        float(np.max(radar_down_E)) > 12.0 * float(np.median(radar_down_E) + 1e-6)
        and float(np.max(radar_down_E)) > 10.0
    )

    # Pre-impact tipping activity (clips the floor shock so it doesn't blind tipping correlation)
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

    # Known laptop co-trigger offset for Pressure Mat (independent of Dummy)
    known_pressure_offset = None
    if pressure is not None:
        if args.pressure_offset is not None:
            known_pressure_offset = float(args.pressure_offset)
        elif co_trig_p_start is not None:
            radar_start_utc = meta.get("recording_start_utc_s")
            if radar_start_utc is not None and abs(pressure.t0_utc_s - float(radar_start_utc)) < 30.0:
                known_pressure_offset = float(pressure.t0_utc_s - float(radar_start_utc))
            else:
                known_pressure_offset = float(co_trig_p_start)

    result = {
        "radar_npz": os.path.basename(radar_path),
        "dummy_source": os.path.basename(dummy_path),
    }
    lags = scores = None
    human_delay_s = 0.0
    onbed_r = None

    force_contact_s, robot_move_s, force_data = detect_force_contact_radar_s(trial_dir, meta)
    if args.no_delay_comp:
        force_contact_s = None

    dummy_onset_s = detect_dummy_motion_onset_s(t_d_act, d_act)

    if args.offset is not None:
        offset = args.offset
        result.update(method="manual")
    elif force_contact_s is not None:
        offset, score, xc_offset, impact_locked, lags, scores = estimate_force_guided_xcorr_offset(
            t_r=t_r,
            radar_E=radar_E,
            radar_down_E=radar_down_E,
            dummy=dummy,
            t_dummy_impact=t_dummy_impact,
            peak_dummy_g=peak_dummy_g,
            force_contact_s=force_contact_s,
            robot_move_s=robot_move_s,
            pressure=pressure,
            pressure_offset=known_pressure_offset,
        )
        human_delay_s = float(push_start - force_contact_s) if push_start is not None else 0.0
        c_src = (force_data or {}).get("contact_source") or "force"
        method_name = "force_guided_xcorr_impact_refined" if impact_locked else "force_guided_xcorr"
        imp_note = f", impact-refined from {xc_offset:+.3f}s" if impact_locked else ""
        print(
            f"Sync   (Radar<->Dummy): GSV {c_src} contact={force_contact_s:.3f}s -> "
            f"multi-sensor xcorr T0={offset:+.3f}s (r={score:.3f}{imp_note}, "
            f"T0-contact={offset - force_contact_s:+.3f}s, robot move={robot_move_s:.3f}s"
            + (f", PUSH_START={push_start:.3f}s" if push_start is not None else "")
            + f", peak {peak_dummy_g:.1f}g at t_dummy={t_dummy_impact:.3f}s)"
        )
        result.update(
            method=method_name,
            dummy_motion_onset_s=round(float(dummy_onset_s), 4) if dummy_onset_s is not None else None,
            force_contact_source=c_src,
            force_contact_radar_s=round(float(force_contact_s), 4),
            xcorr_offset_s=round(float(xc_offset), 4),
            impact_refined=bool(impact_locked),
            trigger_minus_force_contact_s=round(float(offset - force_contact_s), 4),
            robot_move_radar_s=round(robot_move_s, 4) if robot_move_s is not None else None,
            push_start_radar_s=round(float(push_start), 4) if push_start is not None else None,
            human_reaction_delay_s=round(human_delay_s, 4) if push_start is not None else None,
            dummy_floor_impact_s=round(t_dummy_impact, 4),
            dummy_floor_impact_radar_s=round(offset + t_dummy_impact, 4),
            dummy_peak_g=round(peak_dummy_g, 2),
            xcorr_peak=round(score, 4),
        )
    elif push_start is not None and has_long_push_to_impact:
        # Anchor CrashSoft T0=0s (physical back contact trigger) relative to PUSH_START,
        # correcting for the operator's visual reaction delay via on-bed cross-correlation.
        coarse = float(push_start)
        p_push_in_mat_s = max(0.0, coarse - float(co_trig_p_start)) if co_trig_p_start is not None else 0.0
        if pressure is not None and not args.no_delay_comp:
            human_delay_s, onbed_r = estimate_human_reaction_delay(
                pressure, dummy, t_dummy_impact, p_push_time_s=p_push_in_mat_s
            )
        offset = coarse - human_delay_s
        _, _, lags, scores = xcorr_offset(t_r, radar_E, t_d_act, d_act_tipping, 0.0, float(t_r[-1]))
        score = float(np.interp(offset, lags, np.nan_to_num(scores, nan=0.0)))
        if onbed_r is not None:
            print(
                f"Sync   (Radar<->Dummy): PUSH_START={coarse:.3f}s, human reaction delay={human_delay_s:.3f}s "
                f"(on-bed r={onbed_r:.3f}) -> T0={offset:.3f}s in radar time "
                f"(impact {peak_dummy_g:.1f}g at t_dummy={t_dummy_impact:.3f}s)"
            )
        else:
            print(
                f"Direct (Radar<->Dummy): anchored CrashSoft T0=0s to PUSH_START={push_start:.3f}s "
                f"(floor impact {peak_dummy_g:.1f}g at t_dummy={t_dummy_impact:.3f}s -> t_radar={offset + t_dummy_impact:.3f}s)"
            )
        result.update(
            method="push_start_onbed_xcorr" if onbed_r is not None else "push_start_anchor",
            coarse_offset_s=round(coarse, 4),
            push_start_radar_s=round(coarse, 4),
            human_reaction_delay_s=round(human_delay_s, 4),
            onbed_xcorr_r=round(onbed_r, 4) if onbed_r is not None else None,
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

    # --- Contact-onset sync: dummy motion onset <-> pressure-mat unloading onset ---------
    # One method for hardware and software triggers.  The force-guided xcorr / floor-impact
    # lock above stays as a cross-check.
    onset_info = detect_dummy_motion_onset_v2(dummy)
    contact_radar_s = None
    mat_onset_radar_s = None
    if (pressure is not None and known_pressure_offset is not None
            and pressure.events.get("unloading_onset_s") is not None):
        mat_onset_radar_s = float(pressure.events["unloading_onset_s"]) + float(known_pressure_offset)
    impact_lock_offset = offset if result.get("impact_refined") else None
    if args.offset is None and not args.no_contact_sync and mat_onset_radar_s is not None \
            and onset_info["onset_s"] is not None:
        flags = []
        crosscheck_offset = offset
        crosscheck_method = result.get("method")
        contact_offset = mat_onset_radar_s - MAT_ONSET_DELAY_S - onset_info["onset_s"]
        if onset_info["moving_at_start"]:
            if impact_lock_offset is not None:
                offset = float(impact_lock_offset)
                method = "floor_impact_lock (dummy moving at record start)"
            else:
                offset = float(contact_offset)
                method = "mat_contact_onset (onset may precede the record)"
            flags.append("dummy already moving at record start (late software click?)")
        else:
            offset = float(contact_offset)
            method = "mat_contact_onset"
        diff = None
        if impact_lock_offset is not None:
            diff = float(offset - impact_lock_offset)
            if abs(diff) > CROSSCHECK_TOL_S:
                flags.append(f"floor-impact lock differs by {diff:+.2f} s")
        contact_radar_s = offset + float(onset_info["onset_s"])
        result.update(
            method=method,
            crosscheck_method=crosscheck_method,
            crosscheck_offset_s=round(float(crosscheck_offset), 4),
            impact_lock_offset_s=round(float(impact_lock_offset), 4) if impact_lock_offset is not None else None,
            impact_lock_minus_contact_s=round(-diff, 4) if diff is not None else None,
            dummy_motion_onset_s=round(float(onset_info["onset_s"]), 4),
            dummy_moving_at_record_start=bool(onset_info["moving_at_start"]),
            mat_unloading_onset_radar_s=round(mat_onset_radar_s, 4),
            mat_onset_delay_s=MAT_ONSET_DELAY_S,
            contact_radar_s=round(contact_radar_s, 4),
            trigger_minus_contact_s=round(-float(onset_info["onset_s"]), 4),
            flags=flags,
        )
        if force_contact_s is not None:
            result["trigger_minus_force_contact_s"] = round(float(offset - force_contact_s), 4)
        if "dummy_floor_impact_s" in result:
            result["dummy_floor_impact_radar_s"] = round(offset + float(result["dummy_floor_impact_s"]), 4)
        print(
            f"Sync   (Radar<->Dummy): CONTACT-ONSET T0={offset:+.3f}s [{method}] "
            f"(mat unloading {mat_onset_radar_s:.3f}s - {MAT_ONSET_DELAY_S:.3f}s = dummy onset "
            f"{onset_info['onset_s']:+.3f}s in CrashSoft time; cross-check {crosscheck_method} "
            f"{crosscheck_offset:+.3f}s)" + ("".join(f"\n   [flag] {f}" for f in flags))
        )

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
            # Direct hardware/software co-trigger on the same host UTC clock
            radar_start_utc = meta.get("recording_start_utc_s")
            if radar_start_utc is not None and abs(pressure.t0_utc_s - float(radar_start_utc)) < 30.0:
                pressure_offset = float(pressure.t0_utc_s - float(radar_start_utc))
                p_method = "co_triggered_utc"
            else:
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
        p_events_dummy = {}
        for k, v in pressure.events.items():
            if k.endswith("_s") and not k.endswith("_per_s") and k != "unloading_duration_s" and isinstance(v, (int, float)):
                p_events_radar[k.replace("_s", "_radar_s")] = round(float(v + pressure_offset), 3)
                p_events_dummy[k.replace("_s", "_dummy_s")] = round(float(v + pressure_offset - offset), 3)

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
            "events_dummy_time": p_events_dummy,
            "note": "t_radar = t_pressure + pressure_offset_s; t_dummy = t_radar - offset_s",
        }

    # --- Build synced dataset ---
    t_frames_dummy = t_r - offset
    f_mean, f_peak = per_frame_dummy(dummy, t_frames_dummy, frame_T)
    triax = group_triaxial(dummy)
    triax_names = list(triax.keys())
    triax_arr = np.vstack([triax[k] for k in triax_names])

    save_dict = dict(
        reference_clock=np.array("dummy_T0"),
        human_reaction_delay_s=float(human_delay_s),
        offset_s=offset,
        radar_time_s=t_r,
        radar_time_dummy_s=(t_r - offset).astype(np.float64),
        radar_motion_energy=radar_E,
        radar_downward_fall_energy=radar_down_E,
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
            pressure_time_dummy_s=(pressure.time_s + pressure_offset - offset).astype(np.float64),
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

    if trial_dir is not None and trial_dir.name.lower().startswith("trial"):
        stem = trial_dir.name
    else:
        stem = os.path.splitext(os.path.basename(radar_path))[0]
    base = str(outdir_path / stem)
    if not args.no_delay_comp:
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
    has_f = force_data is not None
    show_xcorr_panel = (lags is not None) and (result.get("method") == "xcorr")
    n_rows = (4 if has_p else 2) + (1 if has_f else 0) + (1 if show_xcorr_panel else 0)
    use_dummy_ref = (args.time_ref == "dummy")
    use_contact_t0 = contact_radar_s is not None
    use_force_t0 = (not use_contact_t0) and (force_contact_s is not None) and (args.offset is None)
    if use_contact_t0:
        plot_zero_radar_s = float(contact_radar_s)
    else:
        plot_zero_radar_s = float(force_contact_s) if use_force_t0 else float(offset)
    t_shift = -plot_zero_radar_s if use_dummy_ref else 0.0
    fig, ax = plt.subplots(
        n_rows, 1, figsize=(13, 3.0 * n_rows),
        sharex=(not show_xcorr_panel or not use_dummy_ref)
    )
    x_min, x_max = float(t_r[0] + t_shift), float(t_r[-1] + t_shift)

    # Panel 0: Aligned Normalized Activity Signals
    if has_radar_fall_burst:
        ax[0].plot(t_r + t_shift, zscore_log(radar_down_E), lw=1.6, color="#1f77b4", label="Radar downward fall energy (+v, 1.2–2.5m)")
    else:
        ax[0].plot(t_r + t_shift, zscore_log(radar_E), lw=1.6, color="#1f77b4", label="Radar MTI motion energy (0.3–2.5m)")
    ax[0].plot(t_d_act + offset + t_shift, zscore_log(d_act_tipping), lw=1.4, color="#ff7f0e", alpha=0.85, label="Dummy tipping/fall activity")
    if has_p:
        ax[0].plot(
            pressure.time_s + pressure_offset + t_shift,
            zscore_log(pressure.activity),
            lw=1.5,
            color="#2ca02c",
            alpha=0.85,
            label="Pressure mat unloading + Mat IMU activity",
        )
    ax[0].set_title("1. Synchronized Multi-Sensor Timeline", pad=20, fontweight="bold")
    ax[0].set_ylabel("Normalized\nActivity [z]")
    ax[0].set_xlim(x_min, x_max)
    ax[0].legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=8, ncol=3, frameon=False)
    ax[0].grid(True, alpha=0.25)

    row_idx = 1
    if has_p:
        tp_plot = pressure.time_s + pressure_offset + t_shift
        # Panel 1: Pressure Mat Total Load & Top Active Sensors
        ax_p = ax[row_idx]
        ax_p.plot(tp_plot, pressure.total_load, color="black", lw=2.0, label="Total Active Load (sum of 20 pixels)")
        top_sensors = np.argsort(pressure.active_load.max(axis=0))[::-1][:5]
        for s_idx in top_sensors:
            if pressure.active_load[:, s_idx].max() > 8.0:
                ax_p.plot(tp_plot, pressure.active_load[:, s_idx], lw=1.0, alpha=0.8, label=f"S{s_idx} (Zone {s_idx//5}, Col {s_idx%5})")
        ax_p_r = ax_p.twinx()
        ax_p_r.fill_between(tp_plot, 0, pressure.unloading_rate, color="crimson", alpha=0.18, label="Unloading rate (-dP/dt)")
        ax_p_r.plot(tp_plot, pressure.unloading_rate, color="crimson", lw=1.0, ls=":", alpha=0.7)
        ax_p_r.set_ylabel("-dP/dt [counts/s]", color="crimson", fontsize=8)
        ax_p_r.tick_params(axis="y", labelcolor="crimson", labelsize=8)

        ax_p.set_ylabel("Pressure Load\n[counts]")
        ax_p.set_xlim(x_min, x_max)
        ax_p.set_title("2. Pressure Mat — Bed Weight & Unloading Rate", pad=30, fontweight="bold")
        ax_p.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=7.5, ncol=3, frameon=False)
        ax_p.grid(True, alpha=0.25)
        row_idx += 1

        # Panel 2: Dual Under-Mattress IMUs (IMU 1 & IMU 2)
        ax_imu = ax[row_idx]
        for imu_id, t_i, acc_i, gyr_i, c_i in [
            (1, pressure.imu1_time_s, pressure.imu1_accel, pressure.imu1_gyro, "#1f77b4"),
            (2, pressure.imu2_time_s, pressure.imu2_accel, pressure.imu2_gyro, "#d62728"),
        ]:
            if len(t_i) > 0:
                n_rest = max(5, min(25, len(acc_i) // 3))
                acc_dev = smooth_imu_signal(np.linalg.norm(acc_i - np.median(acc_i[:n_rest], axis=0), axis=1))
                gyr_dev = smooth_imu_signal(np.linalg.norm(gyr_i - np.median(gyr_i[:n_rest], axis=0), axis=1))
                ax_imu.plot(t_i + pressure_offset + t_shift, acc_dev, lw=1.3, color=c_i, label=f"Mat IMU {imu_id} |a - a_rest| [m/s²]")
                ax_imu.plot(t_i + pressure_offset + t_shift, gyr_dev * 10.0, lw=1.0, ls="--", color=c_i, alpha=0.75, label=f"Mat IMU {imu_id} |ω| × 10 [rad/s]")
        ax_imu.set_xlim(x_min, x_max)
        ax_imu.set_ylabel("Mat IMU\n[m/s² | 10×rad/s]")
        ax_imu.set_title("3. Under-Mattress IMUs — Mattress Vibration & Tilt", pad=22, fontweight="bold")
        ax_imu.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=7.5, ncol=4, frameon=False)
        ax_imu.grid(True, alpha=0.25)
        row_idx += 1

    # Dummy Resultant Accelerations (filtered for low-g noise)
    ax_d = ax[row_idx]
    triax_plot = filter_dummy_triax_for_plot(triax_arr, dummy.fs_hz)
    plot_triax = [
        (k, name) for k, name in enumerate(triax_names)
        if not any(broken in name for broken in BROKEN_DUMMY_SENSORS)
    ]
    for k, name in plot_triax:
        ax_d.plot(dummy.time_s + offset + t_shift, triax_plot[k], lw=1.0, label=name)
    if has_long_push_to_impact:
        ax_d.set_yscale("symlog", linthresh=0.1, linscale=0.5)
        plotted_idx = [k for k, _ in plot_triax]
        y_max_src = triax_arr[plotted_idx] if plotted_idx else triax_arr
        y_top = max(float(np.nanmax(y_max_src)) * 1.4, 2.0)
        ax_d.set_ylim(0.0, y_top)
        ticks = [tk for tk in (0, 0.1, 1, 10, 100) if tk <= y_top]
        ax_d.set_yticks(ticks)
        ax_d.set_yticklabels([str(tk) for tk in ticks])
        t_imp_plot = offset + t_dummy_impact + t_shift
        if x_min <= t_imp_plot <= x_max:
            ax_d.axvline(t_imp_plot, color="crimson", ls=":", lw=1.2, alpha=0.85)
            ax_d.text(t_imp_plot - 0.05, peak_dummy_g * 0.92, f"Floor Impact ({peak_dummy_g:.0f} g) ", color="crimson", ha="right", va="top", fontsize=8, fontweight="bold")
    ax_d.set_xlim(x_min, x_max)
    ax_d.set_ylabel("Dummy |a| [g]\n(log scale)" if has_long_push_to_impact else "Dummy |a| [g]")
    panel_num = row_idx + 1
    d_pad = 30 if len(plot_triax) > 3 else 20
    ax_d.set_title(f"{panel_num}. Crash-Test Dummy — Head and Thorax Acceleration", pad=d_pad, fontweight="bold")
    if len(plot_triax) <= 12:
        ax_d.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=7.5, ncol=3, frameon=False)
    ax_d.grid(True, alpha=0.25)
    row_idx += 1

    # Panel 5 (optional): 6-Axis Force & Moment Sensor (Robot Push)
    if has_f:
        ax_f = ax[row_idx]
        tf_plot = force_data["t_radar_s"] + t_shift
        d_ch_p = force_data["d_ch"]
        l1, = ax_f.plot(tf_plot, d_ch_p[:, 0], lw=1.4, color="#2563eb", label="ΔFx (ch1) [N]")
        l2, = ax_f.plot(tf_plot, d_ch_p[:, 1], lw=1.4, color="#16a34a", label="ΔFy (ch2) [N]")
        l3, = ax_f.plot(tf_plot, d_ch_p[:, 2], lw=1.4, color="#ea580c", label="ΔFz (ch3) [N]")
        ax_f.axhline(0.0, color="#9ca3af", ls=":", lw=0.8)
        ax_f.set_xlim(x_min, x_max)
        ax_f.set_ylabel("Robot ΔForce\n[N]")

        ax_m = ax_f.twinx()
        l4, = ax_m.plot(tf_plot, d_ch_p[:, 3], lw=1.2, ls="--", color="#7c3aed", alpha=0.85, label="ΔMx (ch4) [Nm]")
        l5, = ax_m.plot(tf_plot, d_ch_p[:, 4], lw=1.2, ls="--", color="#db2777", alpha=0.85, label="ΔMy (ch5) [Nm]")
        l6, = ax_m.plot(tf_plot, d_ch_p[:, 5], lw=1.2, ls="--", color="#0891b2", alpha=0.85, label="ΔMz (ch6) [Nm]")
        ax_m.set_ylabel("ΔMoment [Nm]", color="#7c3aed", fontsize=8)
        ax_m.tick_params(axis="y", labelcolor="#7c3aed", labelsize=8)

        panel_num = row_idx + 1
        glitch_note = " (saturation spikes clipped)" if force_data["has_glitch_clipped"] else ""
        ax_f.set_title(f"{panel_num}. 6-Axis Force & Moment Sensor — Robot Push{glitch_note}", pad=22, fontweight="bold")
        handles = [l1, l2, l3, l4, l5, l6]
        ax_f.legend(handles=handles, loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=7.5, ncol=6, frameon=False)
        ax_f.grid(True, alpha=0.25)
        row_idx += 1

    # Draw T0 and radar event lines on all time-series panels
    t0_base = ("T0: Contact (0.00s)" if use_contact_t0
               else "T0: Force Contact (0.00s)" if use_force_t0 else "T0: Back Trigger (0.00s)")
    t0_put_right = (0.0 - x_min) < 0.35
    t0_label = f" {t0_base}" if t0_put_right else f"{t0_base} "
    t0_ha = "left" if t0_put_right else "right"
    for a_ in ax[:row_idx]:
        if use_dummy_ref and (x_min <= 0.0 <= x_max):
            a_.axvline(0.0, color="#008080", ls="-", lw=1.2, alpha=0.85)
            a_.text(0.0, a_.get_ylim()[1], t0_label, color="#008080", rotation=90, va="top", ha=t0_ha, fontsize=7.5, fontweight="bold")
        for e in events:
            if e["label"] == "ROBOT_PLAY":
                continue
            ev_t = e["elapsed_s"] + t_shift
            if not (x_min <= ev_t <= x_max):
                continue
            lbl_str = f" {e['label']} ({ev_t:+.2f}s)" if (use_dummy_ref and e["label"] == "PUSH_START") else f" {e['label']}"
            a_.axvline(ev_t, color="k", ls="--", lw=1.0, alpha=0.8)
            a_.text(ev_t, a_.get_ylim()[1], lbl_str, rotation=90, va="top", ha="left", fontsize=7.5, fontweight="bold")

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
        ax_xc.set_xlim(0.0, float(t_r[-1]))
        ax_xc.set_xlabel("Radar Time / Offset [s]")
        ax_xc.set_ylabel("Pearson r")
        ax_xc.set_title(f"{row_idx + 1}. Cross-Correlation Offset Search", pad=20, fontweight="bold")
        ax_xc.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), fontsize=8, ncol=2, frameon=False)
        ax_xc.grid(True, alpha=0.25)
    else:
        xlabel_dummy = ("Time Relative to Contact T0 [s]" if use_contact_t0
                        else "Time Relative to Robot Contact T0 [s]" if use_force_t0
                        else "Time Relative to Dummy Back Trigger T0 [s]")
        ax[-1].set_xlabel(xlabel_dummy if use_dummy_ref else "Radar Time [s]")

    for a_ in ax:
        a_.tick_params(labelbottom=True)

    plt.tight_layout(h_pad=1.5)
    png_suffix = "_sync_no_delay.png" if args.no_delay_comp else "_sync.png"
    out_png = base + png_suffix
    plt.savefig(out_png, dpi=150, bbox_inches="tight")
    img_root = (PROJECT_ROOT / "Image") if (PROJECT_ROOT / "Image").exists() else (PROJECT_ROOT / "image")
    img_dir = img_root / "multi_sensor"
    img_dir.mkdir(parents=True, exist_ok=True)
    img_copy = img_dir / os.path.basename(out_png)
    plt.savefig(img_copy, dpi=150, bbox_inches="tight")
    print(f"Plot     : {out_png} (and {img_copy})")

    backend = plt.get_backend().lower()
    is_interactive = backend not in ("agg", "cairo", "pdf", "ps", "svg", "template")
    if not args.no_show and is_interactive:
        plt.show()


if __name__ == "__main__":
    main()

# Handoff: better head angular-velocity estimate (trials without a gyro)

## Context
`make_head_neck_graphs.py` estimated head angular velocity (ω) for the falls without a 3-axis
gyro (trials 11-44) with a ridge regression (`OmegaModel`). Checked against the gyro trials
51-62, it underestimates the overall peaks by about 0.5x. The main cause is that every input
feature is low-passed at 3 Hz (`_lp(..., 3.0)` in `tilt_omega` and `omega_features`).
Low-passing the real gyro at 3 Hz keeps only 32-51% of its peak.

## Method (`new_graphs/omega_fusion.py` validates it)
- Physics: before the first impact, the upper-neck load cell (EK6264N) is the only load with a
  moment about the head's centre of mass. So `alpha_gyro ~= [Mx My Mz Fx Fy Fz] @ W`, where W is
  6x3 and fitted on the gyro falls, fall phase only.
- Fusion: `omega = lowpass_1Hz(regression) + highpass_1Hz(integral of alpha_neck)`.
- Only valid until the first impact: the first sample with head |a| > 3 g, minus 20 ms. This
  usually fires when the body lands (29 of 37 falls, 0.08-0.5 s before the head peak), not at the
  head strike. After it, an unmeasured floor force acts on the head. Extending the window to the
  head strike was tested and is unreliable (peak ratio 0.46-2.06), so the cut stays at the first
  impact.

Run from the project root: `python new_graphs/omega_fusion.py`. It takes about 2 minutes and
reads the 12 gyro trials' .xls files. The fusion functions live in `make_head_neck_graphs.py`;
`omega_fusion.py` only holds the validation.

## Validation (leave-one-trial-out, 7 gyro falls: 51, 53, 54, 56, 57, 59, 60, fall phase)
| method | peak est/gyro, median (range) | corr | RMS [rad/s] |
| --- | --- | --- | --- |
| current regression | 1.41 (0.70-3.47) | 0.69 | 1.13 |
| fusion, 1 Hz crossover | 1.19 (0.60-1.38) | 0.88 | 0.72 |

## Integration status (done)
- `analyse()` uses the fusion for every fall without a 3-axis gyro (trials 11-16, 18-21,
  23-27, 29, 30, 32-44; 17 is invalid but processed the same way). The curve stops at the first
  impact (dotted line in the ω panels). These trials report no overall peak |ω| and no |α|.
- Every fall, measured or estimated, gets `peak |ω| before first impact`, labelled "median 50%
  of the true peak on gyro falls, range 12-69%".
- `head_neck_metrics.csv`: `peak_head_omega_rad_s` and `peak_head_alpha_rad_s2` hold measured
  gyro values only (`omega_measured` = 1). New columns: `omega_measured`,
  `peak_head_omega_pre_impact_rad_s`, `t_first_impact_s`, `pre_trigger_zero_may_include_motion`.
- No-fall trials without a gyro (1-10, 22, 28, 31, 45-50) still use gravity-tilt kinematics
  in the figures, but their estimates are not written to the CSV.
- Software-trigger trials where the sync script's `moving_at_start` fires (2, 16, 25) are
  flagged: the 0.1 s pre-trigger zero of every channel may include motion.
- `make_setup_summary.py`: panel g plots the pre-impact peak (falls only, triangles =
  estimated), panel h plots measured |α| only.

## Side finding: gyro axis labels
The fitted W is nearly an axis swap: gyro x = -neck x, gyro y = neck z, gyro z = neck y.
The HEAD_GYRO x/y/z labels therefore don't match the neck/head frame. Resultant |ω| is
unaffected; per-axis plots and per-axis comparisons are not. Recording the head being tilted by
hand would check the gyro and neck polarity, and would also settle the Nij sign convention
(NECK_FZ_SIGN / NECK_MY_SIGN).

## Limits
- Fall phase only. In trials 54, 57 and 59 the fall-phase peak is just 11-16% of the overall gyro
  peak, which comes at or after impact. No sensor-based estimate recovers that.
- 7 training/test trials, all from S5/S6; the estimated trials are S2-S4 (different sheets, and
  for S3 a different bed height and feet position). The 1 Hz crossover was chosen on the same 7
  trials, so the validation range is probably optimistic.

## Suggested next steps
1. Fix or document the HEAD_GYRO axis mapping.
2. Keep α only for gyro trials, with one stated differentiation method (20 kHz vs 1 kHz changes
   fall peaks by 6-39%).

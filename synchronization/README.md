# Multi-Sensor Synchronization Methodology & Output Guide (`synchronization/`)

This directory contains the **synchronization scripts** ([`synchronization/scripts/`](scripts/)) and the **processed, time-synchronized multi-modal datasets** (`synchronization/Trial<N>_<YYYYMMDD_HHMMSS>/`, with older runs in `synchronization/archive/`).

It is designed so that anyone joining the project can immediately understand **why** synchronization is needed, **how** the sensor modalities are aligned onto a single clock, and **how to run and load the resulting data** for analysis or machine learning.

---

## Directory Layout & Key Commands

```text
synchronization/
├── scripts/
│   ├── process_trial.py       # Universal runner (runs 3-sensor + 2-sensor sync per trial)
│   ├── sync_dummy_radar.py    # 3-sensor sync: Radar + CrashSoft Dummy + Pressure Mat
│   └── sync_ee_force.py       # 2-sensor sync: UR10e EE Pose + GSV-86 6-Axis Force
├── Trial<N>_<YYYYMMDD_HHMMSS>/ # Per-trial synced outputs (.npz, .json, .csv, .png, .svg)
└── archive/                   # Older legacy synced outputs
```

**Run synchronization from the project root:**
```bash
source .venv/bin/activate

# Interactive selector (choose trial number(s), 'all', or 'latest'):
python synchronization/scripts/process_trial.py

# Process latest trial or all trials without opening plot windows:
python synchronization/scripts/process_trial.py --latest --no-show
python synchronization/scripts/process_trial.py --all --no-show

# Process a specific trial folder:
python synchronization/scripts/process_trial.py recordings/Trial1_20261208_132854 --no-show
```

---

## 1. The Synchronization Problem: Three Independent Sensor Clocks

During a bed-fall experiment, three independent data acquisition systems record the fall simultaneously, each running on its own hardware clock and sampling rate:

| Modality | Hardware | Sampling Rate | Native Time Axis ($t = 0\text{ s}$) |
| :--- | :--- | :--- | :--- |
| **1. Ceiling Radar** | Infineon BGT60TR13C (60 GHz FMCW, 1 TX / 3 RX) | **20 Hz** ($\Delta t \approx 50\text{ ms}$) | **`t_radar`**: Starts when `record_fall_radar.py` begins acquisition. |
| **2. Crash-Test Dummy** | MESSRING CrashSoft M=BUS Triaxial Accelerometers | **20,000 Hz** ($\Delta t = 50\ \mu\text{s}$) | **`t_dummy`**: $T_0 = 0\text{ s}$ is the M=BUS trigger (start of UR10e robot push), with a $-0.1\text{ s}$ pre-trigger buffer. |
| **3. Pressure Mat + Bed IMUs** | BedGuard 20-Pixel Mat + 2× LSM6DS3TR-C Bed IMUs | **~10 Hz** (Mat)<br>**12.5 Hz** (IMUs) | **`t_pressure`**: Starts when the BedGuard recorder opens the CSV stream. |

### The Goal
We use the **Radar timeline (`t_radar`)** as the master reference clock and determine two time offsets ($\Delta t_{\text{dummy}}$ = `offset_s` and $\Delta t_{\text{pressure}}$ = `pressure_offset_s`) so every sample from every sensor maps to the exact same physical instant:

$$t_{\text{radar}} = t_{\text{dummy}} + \Delta t_{\text{dummy}}$$

$$t_{\text{radar}} = t_{\text{pressure}} + \Delta t_{\text{pressure}}$$

---

## 2. Step-by-Step Signal Conditioning (Making Different Sensors Comparable)

Because radar measures RF phase/amplitude reflections, the dummy measures internal 3D acceleration in $g$, and the mattress measures vertical force in resistive counts, we cannot correlate their raw waveforms directly. Instead, `sync_dummy_radar.py` extracts a **1D physical motion activity envelope** from each modality:

### A. Radar Motion Energy (`radar_motion_energy`)
From the raw 4D radar cube `(N_frames, 3_rx, 64_chirps, 128_samples)`:
1. **DC Removal**: Subtract the mean ADC value across each chirp.
2. **Range FFT**: Apply a Hanning window along the 128 fast-time samples and compute the real FFT to obtain range bins, keeping bins between `rmin = 0.3 m` and the floor (`rmax = 2.5 m`).
3. **MTI (Moving Target Indicator)**: Subtract the mean across all 64 chirps within each frame. This cancels out static reflections from the hospital bed frame, mattress, and floor, leaving **only moving targets**.
4. **Frame Energy**: Sum the squared magnitudes $|\text{RangeProfile}|^2$ across all 3 RX antennas, 64 chirps, and active range bins to produce one scalar motion-energy value per radar frame.

### B. Dummy Accelerometer Activity (`dummy_activity`)
From the 20 kHz CrashSoft channels (`data_g`):
1. **Gravity / Rest Removal**: Compute each channel's resting median over the first `0.3 s` and subtract it.
2. **Combined Deviation**: Sum the squared deviations $\sum_c (a_c(t) - a_{c,\text{rest}})^2$ across all triaxial channels.
3. **Radar-Matched Moving RMS**: Compute a trailing moving Root-Mean-Square (RMS) over a window equal to one radar frame period ($50\text{ ms}$) and decimate to $1\text{ kHz}$.
4. **Floor-Impact Clipping (`d_act_tipping`)**: When the dummy hits the floor, head/pelvis accelerometers spike to **150–200 g**, whereas the 3-second robot push and tipping phase is only **1–5 g**. To prevent the massive floor impact spike from blinding cross-correlation during the tipping phase, `d_act_tipping` caps the pre-impact activity envelope at $1.5\times$ the 99th percentile of the pre-impact motion.

### C. Pressure Mat De-Jittering & Combined Activity (`load_pressure_recording`)
In [`helpers/pressure_loader.py`](../helpers/pressure_loader.py):
1. **USB Serial Batch De-Jittering**: Because the microcontroller sends 10 Hz frames over USB serial in bursts, raw host arrival timestamps have jitter. We fit a lower-envelope linear clock ($t_k = t_0 + k \cdot \Delta t$) across batch boundaries to reconstruct the true uniform sampling grid.
2. **Mattress Unloading Rate ($-dP/dt$)**: As the dummy tips off the bed, its weight leaves the 20 pressure pixels. We compute the positive unloading rate:
   $$\text{Unloading Rate}(t) = \max\left(0,\ -\frac{d}{dt}\sum_{i=0}^{19} \text{Raw}_i(t)\right)$$
3. **Bed Frame IMU Recoil**: When the UR10e pushes the dummy and when the dummy tips over the bed edge, the hospital bed frame vibrates. We compute the dynamic acceleration and angular velocity deviation from rest across both bed IMUs (`IMU1` and `IMU2`).
4. **Combined Pressure/Bed Activity**:
   $$\text{Activity}_{\text{pressure}}(t) = \text{Unloading Rate}(t) + 25 \cdot \left(\|\mathbf{a}_{\text{IMU}} - \mathbf{a}_0\| + 5\|\boldsymbol{\omega}_{\text{IMU}} - \boldsymbol{\omega}_0\|\right)$$

### D. Log-Compression & Z-Score Normalization (`zscore_log`)
Before comparing any two activity signals, both are passed through a log-ratio transform followed by Z-score standardization:
$$y = \ln\left(1 + \frac{x}{\text{median}(x) + \epsilon}\right), \qquad z = \frac{y - \mu_y}{\sigma_y}$$
This compresses extreme spikes and puts radar energy, dummy $g$'s, and mattress unloading rates on the exact same dimensionless scale.

---

## 3. How the Time Offsets & Sampling Rates Are Aligned

### Step 1: Aligning Radar $\leftrightarrow$ Dummy (`offset_s`) & Human Reaction Delay
The script selects the most accurate method available for the trial:

* **Method 1 — `PUSH_START` + On-Bed Cross-Correlation (`method: "push_start_onbed_xcorr"`)**:
  Used for full robot-push fall trials where the physical CrashSoft contact trigger taped behind the dummy's back defines **`T0 = 0.00 s`**, and the operator presses `p` (`PUSH_START`) upon seeing the robot touch the dummy.
  * Because `PUSH_START` is pressed after a short human visual reaction delay ($\Delta t_{\text{human}} \in [0.00\text{ s}, 0.50\text{ s}]$), `estimate_human_reaction_delay()` isolates the **on-bed window** (`0.0 s` to `t_impact - 0.45 s`) of the smoothed (`0.10 s` moving RMS) dummy accelerometers and slides the Pressure Mat's `unloading_rate + Mat IMU` activity across `[0.00 s, 0.50 s]` in `2 ms` steps.
  * At each step, **Pearson correlation ($r$)** scores the unitless shape match across all overlapping points, picking the delay that aligns the dummy's bed-exit drop with the mat's `Peak -dP/dt` (for example, `0.232 s` in trial `20261113_154906`).
  * Setting `offset_s = push_start - human_reaction_delay_s` locks `T0 = 0.00 s` onto the master timeline.
* **Method 2 — Coarse Event Marker + Full Cross-Correlation (`method: "xcorr"`)**:
  For legacy trials without a co-triggered pressure recording or without a $>20\,g$ floor impact, `xcorr_offset()` searches $\pm 1.0\text{ s}$ around `SYNC_TAP` / `PUSH_START` (or the full recording) in $2\text{ ms}$ steps to maximize Pearson $r$ between `zscore_log(radar_E)` and `zscore_log(d_act)`.

### Step 2: Aligning Radar $\leftrightarrow$ Pressure Mat (`pressure_offset_s`)
* **Method 1 — Co-Triggered Recording (`method: "co_triggered_push_start"`)**:
  When recorded with `record_fall_radar.py`, the Pressure Mat and Radar run on the same laptop clock (`started_radar_elapsed_s` saved in `_meta.json`), giving an exact software alignment (`pressure_offset_s = started_radar_elapsed_s`).
* **Method 2 — Joint Cross-Correlation Triangle (`method: "joint_xcorr_triangle"` / `"xcorr_radar_pressure"`)**:
  For legacy recordings started manually without co-trigger metadata, the script computes both direct Radar $\leftrightarrow$ Pressure and Dummy $\leftrightarrow$ Pressure cross-correlations and averages them if triangle closure error is $\le 0.25\text{ s}$.

### Step 3: Matching Different Sampling Rates onto the 20 Hz Radar Grid (`0.05 s`)
* **Pressure Mat (~10 Hz $\rightarrow$ 20 Hz)**: De-jittered timestamps are **linearly interpolated** (`np.interp`) onto every `0.05 s` radar frame (`per_frame_pressure`).
* **Crash-Test Dummy (20,000 Hz $\rightarrow$ 20 Hz)**: Each `0.05 s` bucket (~1,000 samples) is summarized by **two** values per channel (`per_frame_dummy`):
  * `dummy_frame_mean_g` — **Mean** acceleration (smoothly captures leaning and tilting).
  * `dummy_frame_peak_g` — **Peak** $|a|$ (preserves split-second floor impact spikes like $179\,g$).

---

## 4. Biomechanical Events Automatically Extracted

During synchronization, `helpers/pressure_loader.py` and `synchronization/scripts/sync_dummy_radar.py` automatically detect key fall phases and report them in **both** native sensor time and unified Radar time (`*_radar_s` inside `*_sync.json`):

1. **`PUSH_START`** — Initiation of the push / tipping force.
2. **`unloading_onset_radar_s`** — Last frame before the fall where mattress load is still $\ge 95\%$ of initial seated weight.
3. **`peak_unloading_radar_s`** — Moment of fastest weight loss off the mattress ($\max(-dP/dt)$) as the dummy's center of mass crosses the bed edge.
4. **`half_unloaded_radar_s`** — Moment when $50\%$ of the dummy's weight has left the bed.
5. **`dummy_floor_impact_radar_s`** — Exact millisecond when the dummy impacts the floor (peak triaxial acceleration in $g$, e.g. $179.3\,g$).
6. **`bed_exit_complete_radar_s`** — First frame where net active mattress load drops to $<3\%$ of initial load (bed is completely empty).

---

## 5. Files Saved in This Directory

For every synchronized trial `<TRIAL>`, three files are generated:

### 1. `<TRIAL>_sync.png`
A 4-to-5 panel visual verification plot aligned by default on **`Time Relative to Dummy Back Trigger T0 [s]`** (`T0 = 0.00 s` at the physical robot-push contact trigger; pass `--time-ref radar` to plot on the radar-start axis):

* **Panel 1 — `Synchronized Multi-Sensor Timeline`**:
  Overlays all three sensors on a shared unitless `z`-score scale (`zscore_log`, see Section 2D):
  * **Blue (`Radar MTI motion energy`)**: Per-frame Range FFT ($0.3\text{–}2.5\text{ m}$) with stationary background (bed/floor) subtracted across the 64 chirps (see [`radar/README.md`](../radar/README.md) for the step-by-step radar signal processing walkthrough).
  * **Orange (`Dummy tipping/fall activity`)**: `0.05 s` moving RMS across all 6 accelerometer channels, clipped at $1.5\times$ the pre-impact 99th percentile so gentle leaning and the frog-squat drop remain visible alongside the floor crash.
  * **Green (`Pressure mat unloading + Mat IMU activity`)**: Derived `unloading_rate + 25 × (IMU1 + IMU2)` motion.
* **Panel 2 — `BedGuard 20-Pixel Pressure Mat`**:
  * **Black line (`Total Active Load`)**: Sum of $\max(0,\ \text{Raw} - \text{Baseline} - \text{Drift})$ across **all 20 pixels (`S0–S19`)**, where `Baseline` is the empty-mattress calibration tare stored in the controller and `Drift` tracks slow foam creep/warm-up.
  * **Colored lines**: Top 5 heaviest pixels plotted for clarity (e.g., `S17–S19` along the bed edge `Zone 3`, and `S12–S13` in `Zone 2`).
  * **Pink shaded curve (`-dP/dt`)**: Derived negative time derivative of `total_raw` (`counts/s`), typically showing **Peak 1** (torso leaning forward onto planted feet) and **Peak 2** (buttocks sliding off the mattress edge).
* **Panel 3 — `Under-Mattress IMUs (12.5 Hz)`**:
  Plots the derived linear acceleration deviation (`|a - a_rest|` in $\text{m/s}^2$) and angular velocity (`|ω| × 10` in $\text{rad/s}$, scaled by `10×` purely for visibility on the same Y-axis) from the 2 IMUs built into the mat underneath the mattress, capturing mattress decompression when the dummy slips off the edge.
* **Panel 4 — `Crash-Test Dummy Triaxial Resultant Accelerations (20 kHz)`**:
  Plots the unclipped resultant $|a|$ in $g$ on a **symmetric log (`symlog`)** Y-axis (`0, 0.1, 1, 10, 100 g`) so gentle leaning (`0.1–0.4 g`), the frog-squat drop (`~1 g`), and the floor crash (`179 g`) are all clearly visible together.

### 2. `<TRIAL>_sync.json`
Human-readable JSON summary containing:
* `offset_s`, `method`, `human_reaction_delay_s`, and `onbed_xcorr_r`
* `dummy_floor_impact_s`, `dummy_floor_impact_radar_s`, and `dummy_peak_g`
* `pressure_sync`: `pressure_offset_s`, `triangle_closure_error_s`, correlation scores, and all biomechanical unloading timestamps in pressure time (`events_pressure_time`), radar time (`events_radar_time`), and dummy `T0` time (`events_dummy_time`).

### 3. `<TRIAL>_synced.npz`
Compressed NumPy archive containing both **full-rate synchronized signals** and **frame-aligned features** resampled onto the exact 20 Hz radar frames (ready for ML training):

```python
import numpy as np

d = np.load("synchronization/Trial1_20261208_132854/Trial1_20261208_132854_synced.npz")

# 1. Unified Radar Frame Timeline (20 Hz, shape: [N_radar_frames])
t_radar = d["radar_time_s"]
radar_energy = d["radar_motion_energy"]

# 2. Dummy Accelerometers Resampled per Radar Frame (shape: [N_channels, N_radar_frames])
dummy_frame_mean_g = d["dummy_frame_mean_g"]   # Mean acceleration in each 50ms radar frame
dummy_frame_peak_g = d["dummy_frame_peak_g"]   # Peak |a| in each 50ms radar frame

# 3. Full 20 kHz Dummy Data on Radar Time Axis
t_dummy_on_radar = d["dummy_time_radar_s"]     # t_dummy + offset_s
triax_resultant_g = d["triax_resultant_g"]     # Triaxial resultant |a| [g]

# 4. Pressure Mat Features Resampled per Radar Frame (shape: [N_radar_frames])
p_total_load = d["pressure_frame_total_load"]          # Total active bed load [counts]
p_unloading_rate = d["pressure_frame_unloading_rate"]  # -dP/dt [counts/s]
p_cop_zone = d["pressure_frame_cop_zone"]              # Longitudinal CoP (0=Head .. 3=Foot)
p_cop_lateral = d["pressure_frame_cop_lateral"]        # Lateral CoP (0=Left .. 4=Right)
p_pixels = d["pressure_frame_active_pixels"]           # Individual 20 pixels [20, N_radar_frames]
```

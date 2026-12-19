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
python synchronization/scripts/process_trial.py recordings/Trial1_20261210_164651 --no-show
```

---

## 1. The Synchronization Problem: Five Sensors, Two Independent Clocks

During a bed-fall experiment recorded with [`scripts/record_all_sensors.py`](../scripts/record_all_sensors.py), **4 sensors start together on the same laptop clock (`t = 0.000 s`)**, while the **5th sensor (Crash-Test Dummy)** runs on a separate PC with its own independent hardware or software trigger:

| Modality | Hardware | Sampling Rate | Native Clock ($t = 0\text{ s}$) |
| :--- | :--- | :--- | :--- |
| **1. Ceiling Radar** | Infineon BGT60TR13C (60 GHz FMCW, 1 TX / 3 RX) | **20 Hz** ($\Delta t \approx 50\text{ ms}$) | **Laptop master clock (`t_radar`)**: Starts immediately at $t = 0\text{ s}$. |
| **2. UR10e Arm Pose** | UR10e ROS 2 TF (`base_link -> tool0`) | **~50 Hz** | **Same laptop clock** (`t0_perf`): Starts simultaneously with Radar. |
| **3. 6-Axis Force/Torque** | ME-Messsysteme GSV-86 on UR10e wrist | **~50 Hz** | **Same laptop clock** (`t0_perf`): Starts simultaneously with Radar. |
| **4. Pressure Mat + Bed IMUs** | BedGuard 20-Pixel Mat + 2× LSM6DS3TR-C Bed IMUs | **~10 Hz** (Mat)<br>**12.5 Hz** (IMUs) | **Same laptop UTC clock**, but first USB packet arrives ~`0.18–0.21 s` after start. |
| **5. Crash-Test Dummy** | MESSRING CrashSoft M=BUS Triaxial Accelerometers | **20,000 Hz** ($\Delta t = 50\ \mu\text{s}$) | **Separate PC / hardware or software trigger (`t_dummy`)**: $T_0 = 0\text{ s}$ is triggered either by the back contact switch or manually via CrashSoft software trigger (with a $-0.1\text{ s}$ pre-trigger buffer). |

### What Delays Are (and Are Not) Compensated?

In plain English, for current 4-sensor + dummy trials, our scripts only compensate **three clock/USB timing effects**:

1. **Dummy $\leftrightarrow$ Rest of Sensors (`offset_s`)**:
   Because CrashSoft runs on a separate PC (triggered either by the back-contact hardware switch or manually via CrashSoft software trigger), `sync_dummy_radar.py` uses the **6-axis GSV force/moment contact onset** (`force_contact_radar_s`) as the search neighborhood (`[-4.5 s, +2.5 s]`) and slides the dummy's dynamic motion & tilt curves via **multi-sensor cross-correlation** against Radar and Pressure Mat unloading (plus a floor-impact fine lock on fall trials) to find `offset_s` without needing a manual `PUSH_START` keypress.
2. **Pressure Mat Startup Offset (`pressure_offset_s`, typically ~`0.18–0.21 s`)**:
   Even though the pressure mat is told to start at `t = 0.000 s`, it only sends a new frame every `0.10 s` (10 Hz), so the first CSV row actually arrives ~`0.2 s` after the radar starts. Instead of pretending that first row happened at `0.000 s`, we place it at its real UTC arrival offset (`t0_utc_s - recording_start_utc_s`) so it matches the radar clock.
3. **Pressure Mat USB Serial Burst De-Jittering (typically ~`10–20 ms`)**:
   Inside the mat controller, readings are taken at a steady ~`0.100 s` metronome pace, but USB serial buffering causes host arrival gaps to wobble slightly (e.g., `0.106 s, 0.092 s, 0.108 s...`). Fitting a straight, uniform `0.100 s` grid removes those tiny ±10 ms delivery hiccups so the unloading slope (`-dP/dt`) stays clean.

> **Important — What is NOT compensated:**
> * **Physical mattress foam decompression lag is NOT shifted out.** Because the pressure mat stays on its true UTC wall-clock time, any physical delay as the mattress foam decompresses remains visible in the plots and data as it actually occurred.
> * **Radar, UR10e Arm Pose, and GSV Force** already share the same laptop `perf_counter` clock and have **zero** time shift applied by default (`lag = 0.0 s`).
> * Internal sensor/firmware latencies before packets reach the laptop are not separately subtracted.

### The Alignment Equations
Using the **Radar timeline (`t_radar`)** as the master clock, every sensor maps to the same physical instant:

$$t_{\text{radar}} = t_{\text{dummy}} + \Delta t_{\text{dummy}} \qquad (\text{where } \Delta t_{\text{dummy}} = \texttt{offset\_s})$$

$$t_{\text{radar}} = t_{\text{pressure}} + \Delta t_{\text{pressure}} \qquad (\text{where } \Delta t_{\text{pressure}} = \texttt{pressure\_offset\_s})$$

For plots (default `--time-ref dummy`), the timeline is shifted so **`T0 = 0.00 s` marks physical robot-to-dummy contact (`force_contact_radar_s`)** when GSV force data is available (or `offset_s` otherwise), spanning the full ~10 s recording interval.

---

## 2. Step-by-Step Signal Conditioning (Making Different Sensors Comparable)

Because radar measures RF phase/amplitude reflections, the dummy measures internal 3D acceleration in $g$, and the mattress measures vertical force in resistive counts, we cannot correlate their raw waveforms directly. Instead, `sync_dummy_radar.py` extracts a **1D physical motion activity envelope** from each modality:

### A. Radar Motion & Downward-Fall Energy (`radar_motion_energy`, `radar_downward_fall_energy`)
From the raw 4D radar cube `(N_frames, 3_rx, 64_chirps, 128_samples)`:
1. **DC Removal**: Subtract the mean ADC value across each chirp.
2. **Range FFT**: Apply a Hanning window along the 128 fast-time samples and compute the real FFT to obtain range bins, keeping bins between `rmin = 0.3 m` and the floor (`rmax = 2.5 m`).
3. **MTI (Moving Target Indicator)**: Subtract the mean across all 64 chirps within each frame. This cancels out static reflections from the hospital bed frame, mattress, and floor, leaving **only moving targets**.
4. **Frame Energy (`radar_motion_energy`)**: Sum the squared magnitudes $|\text{RangeProfile}|^2$ across all 3 RX antennas, 64 chirps, and active range bins to produce one scalar motion-energy value per radar frame.
5. **Downward-Fall Doppler Energy (`radar_downward_fall_energy`)**: Apply a second Hanning-windowed FFT across the 64 chirps (`2D Range-Doppler`) restricted to downward velocities (`+0.4` to `+3.5 m/s`) in the bed-to-floor zone (`1.2–2.5 m`), rejecting horizontal UR10e arm motion and isolating free-fall toward the floor.

### B. Dummy Accelerometer Activity & Dynamic Motion (`dummy_activity`, `estimate_force_guided_xcorr_offset`)
From the healthy 20 kHz CrashSoft channels (`data_g`, excluding broken sensor `A496271`):
1. **Moving-RMS Activity (`dummy_activity` / `d_act_tipping`)**: Subtract each channel's initial resting median (`0.3 s`), compute a `50 ms` trailing moving RMS across channels (decimated to `1 kHz`), and cap pre-impact values at $1.5\times$ the pre-impact 99th percentile on fall trials (`>= 7 g`) so gentle leaning stays visible alongside `100–350 g` floor crashes.
2. **Dynamic Motion & Cumulative Tilt (for Cross-Correlation)**: Smooth each channel over `50 ms` to suppress 1-LSB ADC quantization noise, then extract both **instantaneous dynamic motion** ($\|\Delta \mathbf{a}/\Delta t\| + 4\cdot\text{HF\_RMS}$, which returns to `0` whenever the dummy stops moving) and **cumulative tilt** ($\|\mathbf{a}_{\text{smooth}}(t) - \mathbf{a}_0\|$, capped at `1.8 g` to match cumulative mattress weight unloading).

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

### Step 1: Aligning Radar $\leftrightarrow$ Dummy (`offset_s`)
The script automatically selects the most accurate method available for the trial:

* **Method 0 — Contact-Onset Sync (`method: "mat_contact_onset"`)** *(default since v2; identical for hardware and software triggers)*:
  Aligns one physical moment seen on both clocks: the robot starting to move the dummy. On the CrashSoft clock this is the **dummy motion onset** (`detect_dummy_motion_onset_v2`: healthy accelerometers, 1 kHz, 5 ms mean, first 40 ms of the file as rest reference, first deviation > 6 noise units sustained 10 ms, searched through the whole record **including the 0.1 s pre-trigger buffer**, since with the hardware switch the dummy already moves 10–55 ms, median 28 ms, before the trigger fires). On the laptop clock it is the **pressure-mat unloading onset** (mat is co-triggered with the radar). `offset_s = mat_unloading_onset_radar_s − MAT_ONSET_DELAY_S − dummy_motion_onset_s`, with `MAT_ONSET_DELAY_S = 0.733 s` calibrated on the 33 falls whose floor-impact lock (below) fixes the clocks independently; calibrating on hardware-trigger falls and testing on software-trigger falls (and the reverse) gives a 6 ms bias. The force-guided cross-correlation / floor-impact lock (Method 1) still runs as a cross-check: trials where the impact lock differs by > `CROSSCHECK_TOL_S = 0.25 s`, or where the dummy is already moving at the start of the file (late software click; falls then use the impact lock), are listed in `flags`. Why not the GSV force contact: on most trials `force_contact_radar_s` lies within ~0.1 s of the arm starting to move (inertial load on the wrist sensor), not at the real contact; its timing scatter against the impact lock is 2–3× larger than the mat onset's. Use `--no-contact-sync` for the previous behaviour. Plots then use `T0 = 0.00 s` = contact (dummy motion onset on the radar clock, `contact_radar_s`).
* **Method 1 — Force-Guided Multi-Sensor Cross-Correlation (`method: "force_guided_xcorr"` / `"force_guided_xcorr_impact_refined"`)** *(default before v2; now the cross-check of Method 0)*:
  Uses the co-recorded UR10e EE pose + GSV-86 force/moment CSVs to find when the robot touches the dummy (`force_contact_radar_s`), then searches `[force_contact_radar_s - 4.5 s, force_contact_radar_s + 2.5 s]` (5 ms step) by jointly correlating dynamic dummy motion (`|da/dt|` + high-frequency vibration) and cumulative tilt against Radar MTI, Radar downward-fall Doppler, and Pressure Mat unloading + IMUs. For fall trials where a `>= 7 g` floor impact occurs inside the radar window, it refines `offset_s` by locking the first floor strike to the Radar downward-fall velocity peak. Works seamlessly for early software triggers, late software triggers, and hardware back-contact triggers without requiring `PUSH_START`.
* **Method 2 — `PUSH_START` + On-Bed Cross-Correlation (`method: "push_start_onbed_xcorr"`)** *(older trials without GSV force)*:
  Used when GSV force data is absent and the operator presses `p` (`PUSH_START`) upon seeing the robot touch the dummy. `estimate_human_reaction_delay()` estimates the human visual reaction delay ($\Delta t_{\text{human}} \in [0.00\text{ s}, 0.50\text{ s}]$) by sliding the Pressure Mat's activity against the dummy's on-bed motion, then sets `offset_s = push_start - human_reaction_delay_s`.
* **Method 3 — Coarse Event Marker + Full Cross-Correlation (`method: "xcorr"`)** *(legacy fallback)*:
  For legacy trials without force data, co-triggered pressure, or a $>20\,g$ floor impact, `xcorr_offset()` searches $\pm 1.0\text{ s}$ around `SYNC_TAP` / `PUSH_START` (or the full recording) in $2\text{ ms}$ steps to maximize Pearson $r$ between `zscore_log(radar_E)` and `zscore_log(d_act)`.

### Step 2: Aligning Radar $\leftrightarrow$ Pressure Mat (`pressure_offset_s`)
* **Method 1 — Co-Triggered Laptop UTC Clock (`method: "co_triggered_utc"` / `"co_triggered_push_start"`)** *(default)*:
  When recorded with `record_all_sensors.py` or `record_radar_mat.py`, the Pressure Mat and Radar share the same laptop UTC clock (`recording_start_utc_s`), so `pressure_offset_s = pressure.t0_utc_s - recording_start_utc_s` (typically ~`0.18–0.21 s`, accounting for the first 10 Hz USB packet arrival).
* **Method 2 — Joint Cross-Correlation Triangle (`method: "joint_xcorr_triangle"` / `"xcorr_radar_pressure"`)** *(legacy fallback)*:
  For legacy recordings started manually without co-trigger metadata, the script computes both direct Radar $\leftrightarrow$ Pressure and Dummy $\leftrightarrow$ Pressure cross-correlations and averages them if triangle closure error is $\le 0.25\text{ s}$.

### Step 3: Matching Different Sampling Rates onto the 20 Hz Radar Grid (`0.05 s`)
* **Pressure Mat (~10 Hz $\rightarrow$ 20 Hz)**: De-jittered timestamps are **linearly interpolated** (`np.interp`) onto every `0.05 s` radar frame (`per_frame_pressure`).
* **Crash-Test Dummy (20,000 Hz $\rightarrow$ 20 Hz)**: Each `0.05 s` bucket (~1,000 samples) is summarized by **two** values per channel (`per_frame_dummy`):
  * `dummy_frame_mean_g` — **Mean** acceleration (smoothly captures leaning and tilting).
  * `dummy_frame_peak_g` — **Peak** $|a|$ (preserves split-second floor impact spikes like $179\,g$).

---

## 4. Biomechanical Events Automatically Extracted

During synchronization, `helpers/pressure_loader.py` and `synchronization/scripts/sync_dummy_radar.py` automatically detect key fall phases and report them in **both** native sensor time and unified Radar time (`*_radar_s` inside `*_sync.json`):

1. **`force_contact_radar_s`** *(and optional manual `PUSH_START`)* — Exact instant the UR10e makes physical contact with the dummy on the 6-axis GSV force/moment sensor (`T0 = 0.00 s` on plots).
2. **`unloading_onset_radar_s`** — Last frame before the fall where mattress load is still $\ge 95\%$ of initial seated weight.
3. **`peak_unloading_radar_s`** — Moment of fastest weight loss off the mattress ($\max(-dP/dt)$) as the dummy's center of mass crosses the bed edge.
4. **`half_unloaded_radar_s`** — Moment when $50\%$ of the dummy's weight has left the bed.
5. **`dummy_floor_impact_radar_s`** — Exact millisecond when the dummy impacts the floor (peak triaxial acceleration in $g$, e.g. $179.3\,g$).
6. **`bed_exit_complete_radar_s`** — First frame where net active mattress load drops to $<3\%$ of initial load (bed is completely empty).

---

## 5. Files Saved in This Directory

For every synchronized trial `<TRIAL>`, three files are generated:

### 1. `<TRIAL>_sync.png`
A 4-to-5 panel visual verification plot spanning the full ~10 s recording interval, aligned by default on **`Time Relative to Robot Contact T0 [s]`** (`T0 = 0.00 s` at `force_contact_radar_s` when GSV force is present, or `offset_s` otherwise; pass `--time-ref radar` to plot on the radar-start axis):

* **Panel 1 — `Synchronized Multi-Sensor Timeline`**:
  Overlays all three modalities on a shared unitless `z`-score scale (`zscore_log`, see Section 2D):
  * **Blue (`Radar downward fall energy (+v, 1.2–2.5m)` on fall trials, or `Radar MTI motion energy (0.3–2.5m)` on non-fall trials)**: Isolates downward free-fall power when a fall burst is detected, or plots overall MTI motion energy when the dummy stays on the bed (see [`radar/README.md`](../radar/README.md)).
  * **Orange (`Dummy tipping/fall activity`)**: `0.05 s` moving RMS across healthy accelerometer channels, clipped at $1.5\times$ the pre-impact 99th percentile so gentle leaning and the drop remain visible alongside the floor crash.
  * **Green (`Pressure mat unloading + Mat IMU activity`)**: Derived `unloading_rate + 25 × (IMU1 + IMU2)` motion.
* **Panel 2 — `Pressure Mat — Bed Weight & Unloading Rate`**:
  * **Black line (`Total Active Load`)**: Sum of $\max(0,\ \text{Raw} - \text{Baseline} - \text{Drift})$ across **all 20 pixels (`S0–S19`)**, where `Baseline` is the empty-mattress calibration tare stored in the controller and `Drift` tracks slow foam creep/warm-up.
  * **Colored lines**: Top 5 heaviest pixels plotted for clarity (e.g., `S17–S19` along the bed edge `Zone 3`, and `S12–S13` in `Zone 2`).
  * **Pink shaded curve (`-dP/dt`)**: Derived negative time derivative of `total_raw` (`counts/s`), typically showing **Peak 1** (torso leaning forward) and **Peak 2** (sliding off the mattress edge).
* **Panel 3 — `Under-Mattress IMUs — Mattress Vibration & Tilt`**:
  Plots the derived linear acceleration deviation (`|a - a_rest|` in $\text{m/s}^2$) and angular velocity (`|ω| × 10` in $\text{rad/s}$, scaled by `10×` purely for visibility on the same Y-axis) from the 2 IMUs built into the mat underneath the mattress, capturing mattress decompression when the dummy slips off the edge.
* **Panel 4 — `Crash-Test Dummy — Head and Thorax Acceleration`**:
  Plots the unclipped resultant $|a|$ in $g$ on a **symmetric log (`symlog`)** Y-axis (`0, 0.1, 1, 10, 100 g`) so gentle leaning (`0.1–0.4 g`), the drop (`~1 g`), and the floor crash are all clearly visible together.
* **Panel 5 — `6-Axis Force & Moment Sensor — Robot Push`** *(shown when GSV-86 force CSV is present)*:
  Plots low-pass filtered `ΔFx, ΔFy, ΔFz` [N] and `ΔMx, ΔMy, ΔMz` [Nm] relative to the pre-motion resting baseline.

*(When EE pose and GSV force CSVs are present, `process_trial.py` also runs `sync_ee_force.py`, saving `<TRIAL>_ee_force_sync.{png,svg,csv,json}` in the same trial folder.)*
### 2. `<TRIAL>_sync.json`
Human-readable JSON summary containing:
* `offset_s`, `method` (`"force_guided_xcorr"` / `"force_guided_xcorr_impact_refined"`), `force_contact_radar_s`, `xcorr_offset_s`, `impact_refined`, `trigger_minus_force_contact_s`, and `xcorr_peak`
* `dummy_floor_impact_s`, `dummy_floor_impact_radar_s`, and `dummy_peak_g`
* `pressure_sync`: `pressure_offset_s`, `triangle_closure_error_s`, correlation scores, and all biomechanical unloading timestamps in pressure time (`events_pressure_time`), radar time (`events_radar_time`), and dummy `T0` time (`events_dummy_time`).

### 3. `<TRIAL>_synced.npz`
Compressed NumPy archive containing both **full-rate synchronized signals** and **frame-aligned features** resampled onto the exact 20 Hz radar frames (ready for ML training):

```python
import numpy as np

d = np.load("synchronization/Trial1_20261210_164651/Trial1_20261210_164651_synced.npz")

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

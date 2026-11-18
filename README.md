# Patient Bed Fall Detection System

Standardized multi-modal patient bed-fall testbench (joint project between **TUM MIRMI** and **TUM University Hospital**), combining:
* **Ceiling-Mounted 60 GHz FMCW Radar** — Infineon BGT60TR13C (1 TX, 3 RX antennas)
* **BedGuard Pressure Undersheet + Dual Bed IMUs** — 20-pixel resistive pressure mat (~10 Hz) + 2× LSM6DS3TR-C 6-axis IMUs (12.5 Hz)
* **Crash-Test Dummy (MESSRING CrashSoft M=BUS)** — Triaxial accelerometers (20 kHz)
* **Universal Robots UR10e** — Repeatable fall induction from hospital bed

---

## ⚙️ 1. Environment Setup (First-Time Installation)

Clone the repository and create a local Python virtual environment (`.venv`) from the project root:

### Linux / macOS
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

### Windows (PowerShell)
```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install --upgrade pip
pip install -r requirements.txt
```

### Installing the Infineon Radar SDK (Required Only for Live Radar Recording)
All offline replay and synchronization scripts (`replay_fall_radar.py`, `replay_pressure_sensor.py`, `sync_dummy_radar.py`) work immediately after `pip install -r requirements.txt`.

To record live data from the **BGT60TR13C** radar sensor (`record_fall_radar.py`), install the Infineon `ifxradarsdk` wheel matching your operating system:

```bash
# Linux (x86_64)
pip install radar_sdk/radar_sdk/python_wheels/ifxradarsdk-*-linux_x86_64.whl

# Windows (64-bit)
pip install radar_sdk/radar_sdk/python_wheels/ifxradarsdk-*-win_amd64.whl

# macOS (Universal2)
pip install radar_sdk/radar_sdk/python_wheels/ifxradarsdk-*-macosx_10_14_universal2.whl
```

---

## 📂 2. Directory Structure & Where Recordings Are Stored

```plaintext
PatientBedFallDetectionSystem/
├── radar_recordings/      # Raw radar cubes (.npz) + trial metadata (_meta.json)
├── mat_recordings/        # Pressure mat frames (.csv) + companion dual bed IMUs (_imu.csv)
├── dummy_recording/       # CrashSoft dummy accelerometer exports (.xls / .csv / ISO-MME)
├── synced_recordings/     # Processed & time-aligned multi-sensor outputs (*_synced.npz, *_sync.json, *_sync.png)
├── Image/                 # Latest synchronization summary plots (*.png)
├── scripts/               # Recording, replay, and multi-sensor synchronization scripts
├── helpers/               # Signal processing (Range/Doppler FFT, MTI) and data loaders
├── PressureSensor/        # BedGuard live GUI plotter (oob_plotter.py)
└── requirements.txt       # Python dependencies
```

### Data Formats by Folder (Raw vs. Processed)

| Folder | Files Stored | Raw vs. Processed? |
| :--- | :--- | :--- |
| **`radar_recordings/`** | `<TIMESTAMP>_<tag>.npz`<br>`<TIMESTAMP>_<tag>_meta.json` | **100% Raw Sensor Data.** The `.npz` file stores the unprocessed 4D time-domain IF ADC radar cube `frames` of shape `(N_frames, 3_rx, 64_chirps, 128_samples)` (`float32`) straight from `device.get_next_frame()`, along with `frame_indices`, `timestamps_utc_s`, and `timestamps_perf_s`. Range FFT, MTI clutter removal, and Doppler processing are only computed later during replay or synchronization. |
| **`mat_recordings/`** | `bed_recording_<TIMESTAMP>.csv`<br>`bed_recording_<TIMESTAMP>_imu.csv` | **Raw + Device-Calibrated Stream.** The main `.csv` contains 20-pixel raw, calibrated, baseline, and drift values, bed state, IMU roll/pitch angles, and event markers (`PUSH_START`, `LANDED_FLOOR`). The `_imu.csv` file contains 12.5 Hz 3-axis accelerometer and gyroscope readings for both bed IMUs. |
| **`dummy_recording/`** | `<trial>.xls` / `<trial>.csv` | **Raw CrashSoft Export.** 20 kHz accelerometer channels relative to the CrashSoft M=BUS trigger ($T_0 = 0\text{ s}$). |
| **`synced_recordings/`** | `<TIMESTAMP>_<tag>_synced.npz`<br>`<TIMESTAMP>_<tag>_sync.json`<br>`<TIMESTAMP>_<tag>_sync.png` | **Processed & Synchronized Data.** Contains time offsets, radar MTI motion energy, dummy triaxial resultant accelerations resampled to radar frames, and pressure mat load/unloading rates interpolated onto the unified radar timeline. See [`synced_recordings/README.md`](synced_recordings/README.md) for the full synchronization methodology. |

---

## 🚀 3. How to Run Live Recordings

Make sure your virtual environment is activated (`source .venv/bin/activate`) before running the commands below.

### Step A: Start the Pressure Mat Live GUI (Optional but Recommended)
Open a terminal and launch the BedGuard live visualizer to monitor all 20 pressure pixels and bed IMUs in real time:

```bash
python PressureSensor/PlottingScriptTUM/src/oob_plotter.py
```
*(Or run `./PressureSensor/PlottingScriptTUM/start_plotter.sh`)*

* When `record_fall_radar.py` is running simultaneously, it communicates with `oob_plotter.py` over local UDP (`127.0.0.1:50555`) to automatically start, stamp events, and stop the pressure mat recording in `mat_recordings/`.
* If `oob_plotter.py` is **not** open, `record_fall_radar.py` will automatically connect to the BedGuard USB serial port directly in the background.

### Step B: Record Synchronized Radar + Pressure Mat Trial
*(Optional before starting: empty the bed for 5 seconds and click **Calibrate** in the BedGuard dashboard so `Total Active Load` returns cleanly to `0` after a fall).*

In a second terminal from the project root, run:

```bash
python scripts/record_fall_radar.py -t fall_left_01 --notes "Dummy sitting left edge, UR10 push"
```

* By default (`--start-pressure-on-init`), **both** the Radar and Pressure Mat start recording immediately on startup—wait 2–3 seconds for a clean resting baseline before starting the robot push *(pass `--wait-pressure-for-push` to revert to starting the mat on `p`)*.

#### Live Keyboard Controls (work in either the terminal or the `oob_plotter` window):
* **`p`** (or **`1` / `f`** in GUI) — Mark **`PUSH_START`** in both Radar & Pressure Mat (or start the Mat if idle) when you see the robot touch the dummy
* **`m`** — Start Pressure Mat recording manually if idle
* **`l`** (or **`2`** in GUI) — Mark **`LANDED_FLOOR`** when the dummy hits the floor
* **`SPACE`** or **`s`** — Mark **`SYNC_TAP`** (manual tap on dummy/bed)
* **`b`** — Mark **`ON_BED_STATIC`**
* **`q`** or **`Ctrl+C`** — Stop **both** Radar and Pressure Mat recordings and save files to `radar_recordings/` and `mat_recordings/`

---

## 📊 4. How to Replay & Synchronize Recordings

### A. Replay Radar Recording (Range-Time, MTI & Micro-Doppler)
Computes the Range FFT, MTI moving-target profile, and Micro-Doppler velocity spectrogram from the raw radar `.npz` cube in `radar_recordings/`:

```bash
# Replay the latest recording in radar_recordings/
python scripts/replay_fall_radar.py

# Replay a specific file + play 2D Range-Doppler video frame-by-frame
python scripts/replay_fall_radar.py radar_recordings/20261113_154906_trial.npz --play
```

### B. Replay Pressure Mat & Bed IMU Recording (Interactive 4×5 Heatmap)
Opens an interactive GUI with a 4×5 spatial bed heatmap, Center of Pressure (CoP) trajectory, total load & unloading rate ($-dP/dt$), and bed frame IMU vibrations:

```bash
# Replay the latest recording in mat_recordings/
python scripts/replay_pressure_sensor.py

# Replay a specific pressure mat CSV
python scripts/replay_pressure_sensor.py -i mat_recordings/bed_recording_2026-11-13_16-49-09.csv
```

### C. Synchronize All Sensors (Radar + Dummy + Pressure Mat)
Aligns the ceiling radar (`radar_recordings/`), CrashSoft dummy accelerometers (`dummy_recording/`), and pressure mat (`mat_recordings/`) onto a single unified timeline and saves outputs to `synced_recordings/`:

```bash
# Auto-selects the latest trial from radar_recordings/, dummy_recording/, and mat_recordings/
python scripts/sync_dummy_radar.py

# Or specify files explicitly:
python scripts/sync_dummy_radar.py \
  --radar radar_recordings/20261113_154906_trial.npz \
  --dummy dummy_recording/dummyradarmattress_robotpush.csv \
  --pressure mat_recordings/bed_recording_2026-11-13_16-49-09.csv
```

---

## 🧠 5. How Multi-Sensor Synchronization & Charts Work

For a detailed mathematical reference, see [`synced_recordings/README.md`](synced_recordings/README.md), and for a step-by-step walkthrough of how the raw radar cube becomes the blue `Radar MTI motion energy` line, see [`scripts/README.md`](scripts/README.md). Below is a concise overview of how `scripts/sync_dummy_radar.py` aligns the three sensors and generates the 4-panel verification plot (`*_sync.png`):

### 1. Reference Clock (`T0 = 0.00 s`) & Human Reaction Delay Correction
* **Master Reference (`T0 = 0.00 s`)**: The CrashSoft trigger taped behind the dummy's back defines `T0 = 0.00 s` (the physical instant the UR10e arm touches the dummy). All plots default to **`Time Relative to Dummy Back Trigger T0 [s]`** (`--time-ref dummy`; pass `--time-ref radar` to view on the radar-start axis).
* **Radar $\leftrightarrow$ Pressure Mat**: Both are recorded on the same laptop clock (`co_triggered_push_start`).
* **On-Bed Cross-Correlation (`estimate_human_reaction_delay`)**: Because the operator presses `p` (`PUSH_START`) after *seeing* the robot touch the dummy, `PUSH_START` lags `T0` by a human visual reaction delay ($\sim 0.15\text{–}0.35\text{ s}$).
  * To measure this delay without being blinded by the $179\,g$ floor crash, the script isolates the **on-bed window** (`0.0 s` to `t_impact - 0.45 s`) of the smoothed (`0.10 s` moving RMS) dummy accelerometers and slides the Pressure Mat's `unloading_rate + Mat IMU` curve across `[0.00 s, 0.50 s]` in `2 ms` steps.
  * At each step, **Pearson correlation ($r$)** scores the unitless shape match across all overlapping points, picking the delay that aligns the dummy's bed-exit drop with the mat's `Peak -dP/dt`.

### 2. Matching Different Sampling Rates onto the 20 Hz Radar Grid (`0.05 s`)
* **Pressure Mat (~10 Hz $\rightarrow$ 20 Hz)**: Raw host timestamps are first de-jittered for USB serial batching, then **linearly interpolated** (`np.interp`) onto every `0.05 s` radar timestamp.
* **Crash-Test Dummy (20,000 Hz $\rightarrow$ 20 Hz)**: Each `0.05 s` bucket (~1,000 samples) is summarized by **two** values per channel:
  * `dummy_frame_mean_g` — **Mean** acceleration (smoothly captures leaning and tilting).
  * `dummy_frame_peak_g` — **Peak** $|a|$ (preserves split-second floor impact spikes like $179\,g$).

### 3. Understanding the 4 Sync Charts (`*_sync.png`)
1. **Chart 1 — `Synchronized Multi-Sensor Timeline`**:
   Overlays all three sensors on a shared unitless `z`-score scale using `zscore_log(x)`:
   $$y = \ln\!\left(1 + \frac{x}{\text{median}(x)}\right), \qquad z = \frac{y - \mu_y}{\sigma_y}$$
   * **Blue (`Radar MTI motion energy`)**: Per-frame Range FFT ($0.3\text{–}2.5\text{ m}$) with stationary background (bed/floor) subtracted across the 64 chirps.
   * **Orange (`Dummy tipping/fall activity`)**: `0.05 s` moving RMS across all 6 accelerometer channels, clipped at $1.5\times$ the pre-impact 99th percentile so the slow push and frog-squat drop remain visible alongside the floor crash.
   * **Green (`Pressure mat unloading + Mat IMU activity`)**: Derived `unloading_rate + 25 × (IMU1 + IMU2)` motion.
2. **Chart 2 — `BedGuard 20-Pixel Pressure Mat`**:
   * **Black line (`Total Active Load`)**: Sum of $\max(0,\ \text{Raw} - \text{Baseline} - \text{Drift})$ across **all 20 pixels (`S0–S19`)**, where `Baseline` is the empty-mattress calibration tare stored in the controller and `Drift` tracks slow foam creep/warm-up.
   * **Colored lines**: Top 5 heaviest pixels plotted for clarity (e.g., `S17–S19` along the bed edge `Zone 3`, and `S12–S13` in `Zone 2`).
   * **Pink shaded curve (`-dP/dt`)**: Derived negative time derivative of `total_raw` (`counts/s`), typically showing **Peak 1** (torso leaning forward onto planted feet) and **Peak 2** (buttocks sliding off the mattress edge).
3. **Chart 3 — `Under-Mattress IMUs (12.5 Hz)`**:
   Plots the derived linear acceleration deviation (`|a - a_rest|` in $\text{m/s}^2$) and angular velocity (`|ω| × 10` in $\text{rad/s}$, scaled by `10×` for visibility on the same Y-axis) from the 2 IMUs built into the mat underneath the mattress, capturing mattress decompression when the dummy slips off the edge.
4. **Chart 4 — `Crash-Test Dummy Triaxial Resultant Accelerations (20 kHz)`**:
   Plots the unclipped resultant $|a|$ in $g$ on a **symmetric log (`symlog`)** Y-axis (`0, 0.1, 1, 10, 100 g`) so gentle leaning (`0.1–0.4 g`), the frog-squat drop (`~1 g`), and the floor crash (`179 g`) are all clearly visible together.


# Setup, Recording & Replay Instructions

This guide covers everything needed to set up your Python environment, run live multi-sensor recordings, and replay or synchronize trials.

---

## ⚙️ 1. Environment Setup (First-Time Installation)

Clone the repository and create a local Python virtual environment (`.venv`) from the project root:

### Linux / macOS
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r setup_instruction/requirements.txt
```

### Windows (PowerShell)
```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install --upgrade pip
pip install -r setup_instruction/requirements.txt
```

### Installing the Infineon Radar SDK (Required Only for Live Radar Recording)
All offline replay and synchronization scripts (`replay_fall_radar.py`, `replay_pressure_sensor.py`, `sync_dummy_radar.py`) work immediately after `pip install -r setup_instruction/requirements.txt`.

To record live data from the **BGT60TR13C** radar sensor (`record_fall_radar.py`), install the Infineon `ifxradarsdk` wheel matching your operating system:

```bash
# Linux (x86_64)
pip install radar/radar_sdk/radar_sdk/python_wheels/ifxradarsdk-*-linux_x86_64.whl

# Windows (64-bit)
pip install radar/radar_sdk/radar_sdk/python_wheels/ifxradarsdk-*-win_amd64.whl

# macOS (Universal2)
pip install radar/radar_sdk/radar_sdk/python_wheels/ifxradarsdk-*-macosx_10_14_universal2.whl
```

---

## 🚀 2. How to Run Live Recordings

Make sure your virtual environment is activated (`source .venv/bin/activate` or `.\.venv\Scripts\Activate.ps1`) before running the commands below.

### Step A: Start the Pressure Mat Live GUI (Optional but Recommended)
Open a terminal and launch the BedGuard live visualizer to monitor all 20 pressure pixels and under-mattress IMUs in real time:

```bash
python pressure_sensor/PlottingScriptTUM/src/oob_plotter.py
```
*(Or run `./pressure_sensor/PlottingScriptTUM/start_plotter.sh`)*

* When `record_fall_radar.py` is running simultaneously, it communicates with `oob_plotter.py` over local UDP (`127.0.0.1:50555`) to automatically start, stamp events, and stop the pressure mat recording in `recordings/mat_recordings/`.
* If `oob_plotter.py` is **not** open, `record_fall_radar.py` will automatically connect to the BedGuard USB serial port directly in the background.

### Step B: Record Synchronized Radar + Pressure Mat Trial
*(Optional before starting: empty the bed for 5 seconds and click **Calibrate** in the BedGuard dashboard at `https://care.guardian-aid.de` so `Total Active Load` returns cleanly to `0` after a fall).*

In a second terminal from the project root, run:

```bash
python radar/scripts/record_fall_radar.py -t fall_left_01 --notes "Dummy sitting left edge, UR10 push"
```

* By default (`--start-pressure-on-init`), **both** the Radar and Pressure Mat start recording immediately on startup—wait 2–3 seconds for a clean resting baseline before starting the robot push *(pass `--wait-pressure-for-push` to revert to starting the mat on `p`)*.

#### Live Keyboard Controls (work in either the terminal or the `oob_plotter` window):
* **`p`** (or **`1` / `f`** in GUI) — Mark **`PUSH_START`** in both Radar & Pressure Mat (or start the Mat if idle) when you see the robot touch the dummy
* **`m`** — Start Pressure Mat recording manually if idle
* **`l`** (or **`2`** in GUI) — Mark **`LANDED_FLOOR`** when the dummy hits the floor
* **`SPACE`** or **`s`** — Mark **`SYNC_TAP`** (manual tap on dummy/bed)
* **`b`** — Mark **`ON_BED_STATIC`**
* **`q`** or **`Ctrl+C`** — Stop **both** Radar and Pressure Mat recordings and save files to `recordings/radar_recordings/` and `recordings/mat_recordings/`

---

## 📊 3. How to Replay & Synchronize Recordings

### A. Replay Radar Recording (Range-Time, MTI & Micro-Doppler)
Computes the Range FFT, MTI moving-target profile, and Micro-Doppler velocity spectrogram from the raw radar `.npz` cube in `recordings/radar_recordings/`:

```bash
# Replay the latest recording in recordings/radar_recordings/
python radar/scripts/replay_fall_radar.py

# Replay a specific file + play 2D Range-Doppler video frame-by-frame
python radar/scripts/replay_fall_radar.py recordings/radar_recordings/20261113_154906_trial.npz --play
```

### B. Replay Pressure Mat & Bed IMU Recording (Interactive 4×5 Heatmap)
Opens an interactive GUI with a 4×5 spatial bed heatmap, Center of Pressure (CoP) trajectory, total load & unloading rate ($-dP/dt$), and under-mattress IMU vibrations:

```bash
# Replay the latest recording in recordings/mat_recordings/
python radar/scripts/replay_pressure_sensor.py

# Replay a specific pressure mat CSV
python radar/scripts/replay_pressure_sensor.py -i recordings/mat_recordings/bed_recording_2026-11-13_16-49-09.csv
```

### C. Synchronize All Sensors (Radar + Dummy + Pressure Mat)
Aligns the ceiling radar (`recordings/radar_recordings/`), CrashSoft dummy accelerometers (`recordings/dummy_recording/`), and pressure mat (`recordings/mat_recordings/`) onto a single unified timeline (default: `T0 = 0.00 s` at dummy back contact trigger) and saves outputs to `synchronization/synced_recordings/`:

```bash
# Auto-selects the latest trial from recordings/radar_recordings/, recordings/dummy_recording/, and recordings/mat_recordings/
python synchronization/sync_dummy_radar.py

# Or specify files explicitly:
python synchronization/sync_dummy_radar.py \
  --radar recordings/radar_recordings/20261113_154906_trial.npz \
  --dummy recordings/dummy_recording/dummyradarmattress_robotpush.csv \
  --pressure recordings/mat_recordings/bed_recording_2026-11-13_16-49-09.csv

# Plot on the radar-start clock instead of Dummy T0 = 0.00s:
python synchronization/sync_dummy_radar.py --time-ref radar
```

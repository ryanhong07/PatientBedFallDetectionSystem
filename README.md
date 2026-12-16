# Patient Bed Fall Detection System

This repository contains the software, hardware designs, and data-processing pipeline for a standardized patient bed-fall testbench developed by **TUM MIRMI** in collaboration with **TUM University Hospital**. Using a UR10e robot arm to reproduce controlled bed-exit falls with an instrumented crash-test dummy, the system captures synchronized multi-sensor data to benchmark and develop bed-fall detection algorithms.

It records up to **5 synchronized data streams** during every fall trial:
1. **Ceiling 60 GHz Radar** (Infineon BGT60TR13C, 20 Hz)
2. **BedGuard Pressure Mat + 2 Under-Mattress IMUs** (20 pixels @ ~10 Hz + 2 IMUs @ 12.5 Hz)
3. **UR10e Robot Arm End-Effector Position** (ROS 2 TF, ~50 Hz)
4. **6-Axis Force/Torque Sensor** (ME-Messsysteme GSV-86 on the UR10e wrist)
5. **Crash-Test Dummy Accelerometers** (MESSRING CrashSoft M=BUS, 20 kHz ground truth)

---

## Documentation Links
* **Full First-Time Setup & Troubleshooting:** [`setup_instruction/README.md`](setup_instruction/README.md)
* **Synchronization Math & Plot Explanation:** [`synchronization/README.md`](synchronization/README.md)

---

## Folder Map

| Folder | What's Inside |
| :--- | :--- |
| **[`setup_instruction/`](setup_instruction/README.md)** | Complete setup guide, `requirements.txt`, and bundled Linux `ifxradarsdk` wheel. |
| **[`scripts/`](scripts/)** | Main live recorders & utilities:<br>• `record_all_sensors.py` — 4-sensor recorder + auto UR10e push (10 s auto-stop + post-recording data check)<br>• `record_radar_mat.py` — Radar + Pressure Mat recorder (10 s auto-stop + post-recording data check)<br>• `check_connections.py` — Pre-flight check for all sensors and UR10e connection<br>• `import_dummy_data.py` — Auto-import CrashSoft `Trial<N>.xls/.csv` files into `recordings/Trial<N>_*/dummy/` |
| **[`recordings/`](recordings/)** | Raw data organized **one folder per trial** (`recordings/Trial<N>_<YYYYMMDD_HHMMSS>/{radar,mat,force,dummy}/`). |
| **[`synchronization/`](synchronization/README.md)** | Sync scripts in [`synchronization/scripts/`](synchronization/scripts/) (`process_trial.py`, `sync_dummy_radar.py`, `sync_ee_force.py`), per-trial outputs (`synchronization/Trial<N>_<YYYYMMDD_HHMMSS>/`), and legacy outputs (`synchronization/archive/`). |
| **[`Image/`](Image/)** | Latest generated synchronization PNG plots (`Image/multi_sensor/`, `Image/ee_force/`) and archived plots (`Image/archive/`). |
| **[`helpers/`](helpers/)** | Shared signal processing (`DopplerAlgo.py`, `DistanceAlgo.py`, `fft_spectrum.py`) and data loaders (`crashsoft_loader.py`, `pressure_loader.py`). |
| **[`radar/`](radar/)** | Radar replay/visualization scripts (`replay_fall_radar.py`, `replay_pressure_sensor.py`) and original reference recorder. |
| **[`pressure_sensor/`](pressure_sensor/PlottingScriptTUM/README.md)** | BedGuard live 4×5 heatmap GUI (`oob_plotter.py`) and hardware manual. |
| **[`hardware/`](hardware/)** | 3D CAD models for the ceiling radar case and robot/sensor flanges. |
| **[`documents/`](documents/)** & **[`journal/`](journal/)** | Project specifications, slides, and reference papers. |

---

## Key Commands

### 1. Start UR10e ROS 2 Driver *(Terminal 1, without `.venv`)*
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur10e \
  robot_ip:=172.16.15.9 \
  kinematics_params_file:="$HOME/Documents/PatientBedFallDetectionSystem/ROS2_UR10/my_robot_calibration.yaml" \
  headless_mode:=true \
  launch_rviz:=false
```

### 2. Run a Fall Trial *(Terminal 2)*

**Activate environment:**
```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
```

**Full 4-sensor recording + auto UR10e push (10 s auto-stop):**
```bash
python scripts/record_all_sensors.py
```
*(CrashSoft on the dummy PC can use either the back-contact hardware trigger or a manual Software Trigger clicked right after starting the script — no `p` keypress is required.)*

**Without Pressure Mat:**
```bash
python scripts/record_all_sensors.py --no-pressure
```

**Radar + Pressure Mat only (no robot):**
```bash
python scripts/record_radar_mat.py
```

### 3. Import Dummy Data & Synchronize
*(Place CrashSoft `Trial<N>.xls`/`.csv` files in the repo root or pass a source folder, then import & sync)*
```bash
# Optional: auto-import Trial<N>.xls/.csv into recordings/Trial<N>_*/dummy/
python scripts/import_dummy_data.py

# Interactive trial picker (select trial number(s), 'all', or 'latest'):
python synchronization/scripts/process_trial.py

# Non-interactive: process latest trial or all trials
python synchronization/scripts/process_trial.py --latest --no-show
python synchronization/scripts/process_trial.py --all --no-show
```

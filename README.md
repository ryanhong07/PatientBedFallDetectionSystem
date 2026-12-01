# Patient Bed Fall Detection System

Standardized multi-sensor patient bed-fall testbench (**TUM MIRMI × TUM University Hospital**).

It records up to **5 synchronized data streams** during every fall trial:
1. **Ceiling 60 GHz Radar** (Infineon BGT60TR13C, 20 Hz)
2. **BedGuard Pressure Mat + 2 Under-Mattress IMUs** (20 pixels @ ~10 Hz + 2 IMUs @ 12.5 Hz)
3. **UR10e Robot Arm End-Effector Position** (ROS 2 TF, ~50 Hz)
4. **6-Axis Force/Torque Sensor** (ME-Messsysteme GSV-86 on the UR10e wrist)
5. **Crash-Test Dummy Accelerometers** (MESSRING CrashSoft M=BUS, 20 kHz ground truth)

---

## Quick Start (Follow Step 1 → Step 5)

> New laptop? Do the one-time installation in **[`setup_instruction/README.md`](setup_instruction/README.md)** first (takes ~5 minutes: Python `.venv`, ROS 2 Jazzy, static IP `172.16.15.100`).

### Step 1: Plug In the Cables
* **Ethernet cable:** Laptop ↔ UR10e robot
* **USB 1:** Ceiling Radar
* **USB 2:** GSV-86 Force/Torque Sensor *(auto-detected automatically)*
* **USB 3 *(optional / via USB hub)*:** BedGuard Pressure Mat

### Step 2: Check the UR10e Teach Pendant
1. Power on the robot and release brakes.
2. Make sure the arm is at its **starting position** (if not: switch to **Local** → **Program** → `MRBE_team_project/force.urp` → tap **Waypoint 1** → **Move Here** → **press and hold Auto** until it stops).
3. Switch the pendant to **Remote Control** mode.
4. Make sure the path is clear and the **red E-stop** is next to you.

### Step 3: Open Terminal 1 — Start the Robot Driver
*(Do **not** activate `.venv` in this terminal. Keep it open!)*
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur10e \
  robot_ip:=172.16.15.9 \
  kinematics_params_file:="/home/ryan/Documents/PatientBedFallDetectionSystem/ROS2_UR10/my_robot_calibration.yaml" \
  headless_mode:=true \
  launch_rviz:=false
```
Wait until you see **`Configured and activated scaled_joint_trajectory_controller`**.

### Step 4: Open Terminal 2 — Press Enter to Record & Push!
```bash
cd ~/Documents/PatientBedFallDetectionSystem
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate

# Full 4-sensor recording (Radar + Mat + UR10e + Force):
python scripts/record_all_sensors.py

# Or without the Pressure Mat (if you only have 2 USB ports):
python scripts/record_all_sensors.py --no-pressure
```
**Hands-free 10-second run:**
* `0.0 s`: All sensors start recording into `recordings/<YYYYMMDD_HHMMSS>/`.
* `1.0 s`: UR10e automatically pushes (`MRBE_team_project/force.urp`).
* `10.0 s`: Everything stops automatically, saves raw files, and preprocesses pose & force.
* *(Press **`p`** at push contact, **`l`** on landing, or **`q`** / `Ctrl+C` anytime to stop early.)*

### Step 5: Drop Dummy File & Generate All Plots
1. Copy the CrashSoft dummy file (`.csv` or `.xls`) into **`recordings/<YYYYMMDD_HHMMSS>/dummy/`**.
2. Run one command to synchronize everything and create all PNG plots:
   ```bash
   python synchronization/process_trial.py
   ```
3. Open your finished plots in **`synchronization/<YYYYMMDD_HHMMSS>/`** (also copied to **`Image/`**).
4. Before the next trial, return the arm to **Waypoint 1** on the teach pendant (**Local → Move Here → hold Auto → Remote**).

---

## Documentation Links
* **Full First-Time Setup & Troubleshooting:** [`setup_instruction/README.md`](setup_instruction/README.md)
* **Synchronization Math & Plot Explanation:** [`synchronization/README.md`](synchronization/README.md)

---

## Folder Map

| Folder | What's Inside |
| :--- | :--- |
| **[`setup_instruction/`](setup_instruction/README.md)** | Complete setup guide, `requirements.txt`, and bundled Linux `ifxradarsdk` wheel. |
| **[`scripts/`](scripts/)** | Main live recorders:<br>• `record_all_sensors.py` — 4-sensor recorder + auto UR10e push (10 s auto-stop)<br>• `record_radar_mat.py` — Radar + Pressure Mat recorder (10 s auto-stop) |
| **[`recordings/`](recordings/)** | Raw data organized **one folder per trial** (`recordings/<YYYYMMDD_HHMMSS>/{radar,mat,force,dummy}/`), plus older legacy folders. |
| **[`synchronization/`](synchronization/README.md)** | Universal runner (`process_trial.py`), sync scripts (`sync_dummy_radar.py`, `sync_ee_force.py`), and per-trial outputs (`synchronization/<YYYYMMDD_HHMMSS>/`). |
| **[`Image/`](Image/)** | Latest generated synchronization PNG plots and testbench photos. |
| **[`helpers/`](helpers/)** | Shared signal processing (`DopplerAlgo.py`, `DistanceAlgo.py`, `fft_spectrum.py`) and data loaders (`crashsoft_loader.py`, `pressure_loader.py`). |
| **[`radar/`](radar/)** | Radar replay/visualization scripts (`replay_fall_radar.py`, `replay_pressure_sensor.py`) and original reference recorder. |
| **[`pressure_sensor/`](pressure_sensor/PlottingScriptTUM/README.md)** | BedGuard live 4×5 heatmap GUI (`oob_plotter.py`) and hardware manual. |
| **[`hardware/`](hardware/)** | 3D CAD models for the ceiling radar case and robot/sensor flanges. |
| **[`documents/`](documents/)** & **[`journal/`](journal/)** | Project specifications, slides, and reference papers. |

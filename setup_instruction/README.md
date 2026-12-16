# Step-by-Step Setup, Recording & Analysis Guide

This guide walks you through everything from a fresh laptop to running a complete, synchronized bed-fall trial and generating all plots — step by step.

---

## 1. One-Time Laptop Setup (Ubuntu 24.04 LTS)

You only need to do this section **once** on a new machine.

### 1.1 Create the Python Environment (`.venv`) & Install All Python Dependencies
> **Important:** Use `--system-site-packages` so `.venv` works seamlessly alongside ROS 2 Jazzy.

```bash
cd ~/Documents/PatientBedFallDetectionSystem
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r setup_instruction/requirements.txt
```
This single command installs **everything** needed in Python — including `numpy`, `scipy`, `matplotlib`, `pandas`, `PyQt5`, `pyqtgraph`, `pyserial`, `gsv86lib` (GSV-86 force sensor), and the bundled Linux `ifxradarsdk` wheel (Infineon BGT60TR13C radar).

### 1.2 Allow USB Serial Port Access (GSV-86 & Pressure Mat)
```bash
sudo usermod -aG dialout $USER
newgrp dialout
```
*(Log out and log back in once so this group change persists permanently.)*

### 1.3 Install ROS 2 Jazzy & the UR10e Driver (Ubuntu 24.04)
```bash
sudo apt update && sudo apt install -y curl software-properties-common
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-jazzy-ur-robot-driver ros-jazzy-tf2-ros
```

### 1.4 Configure Static Ethernet IP for the UR10e
The UR10e controller uses IP **`172.16.15.9`**. Set your laptop's Ethernet port to **`172.16.15.100`**:
* **Permanent (recommended):** Open Ubuntu **Settings → Network → Wired → IPv4 → Manual**:
  * **Address:** `172.16.15.100`
  * **Netmask:** `255.255.255.0`
  * **Gateway:** *(leave blank so Wi-Fi stays your internet connection)*
* **Or temporary (until reboot):**
  ```bash
  sudo ip addr add 172.16.15.100/24 dev enp0s31f6
  ```
* **Verify connection:**
  ```bash
  ping -c 3 172.16.15.9
  ```
  You should see `0% packet loss` (~`0.4 ms`).

---

## 2. Before Every Trial: Hardware & Safety Checklist

1. **Plug in cables:**
   * **Ethernet:** Laptop ↔ UR10e
   * **USB 1:** Infineon BGT60TR13C Ceiling Radar
   * **USB 2:** ME-Messsysteme GSV-86 6-Axis Force/Torque Sensor *(auto-detected via `/dev/serial/by-id/`)*
   * **USB 3 *(optional / via USB hub)*:** BedGuard Pressure Mat
2. **Prepare the UR10e on the Teach Pendant:**
   * Power on the robot and release brakes.
   * Confirm the arm is at its **starting position** (if unsure, switch to **Local** → **Program** → load `MRBE_team_project/force.urp` → tap **Waypoint 1** → **Move Here** → **press and hold Auto** until it reaches target).
   * Confirm **Installation → URCaps → External Control → Host IP** is `172.16.15.100`.
   * Switch the pendant to **Remote Control** mode (top-right icon).
   * Keep the push path clear and the **red E-stop within reach**.
3. ***(Optional)* Start the Pressure Mat Live GUI** (if using the mat):
   ```bash
   source .venv/bin/activate
   python pressure_sensor/PlottingScriptTUM/src/oob_plotter.py
   ```

---

## 3. Run a Trial (2 Terminals)

### Terminal 1 — Start the UR10e Driver *(do NOT activate `.venv`)*
Keep this terminal running for the whole session:
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur10e \
  robot_ip:=172.16.15.9 \
  kinematics_params_file:="/home/ryan/Documents/PatientBedFallDetectionSystem/ROS2_UR10/my_robot_calibration.yaml" \
  headless_mode:=true \
  launch_rviz:=false
```

or
```
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur10e robot_ip:=172.16.15.9 kinematics_params_file:="${HOME}/my_robot_calibration.yaml" headless_mode:=true launch_rviz:=false
```
Wait until you see **`Configured and activated scaled_joint_trajectory_controller`**.

### Terminal 2 — Record All Sensors & Auto-Run the Robot Push *(ROS 2 + `.venv`)*
```bash
cd ~/Documents/PatientBedFallDetectionSystem
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate

# Full 4-sensor trial (Radar + Pressure Mat + UR10e Pose + GSV-86 Force):
python scripts/record_all_sensors.py

# Or if you only have 2 USB ports (Radar + UR10e Pose + GSV-86 Force, no Mat):
python scripts/record_all_sensors.py --no-pressure
```

**What happens automatically:**
1. **`0.0 s`:** All connected laptop sensors start recording simultaneously into a new trial folder `recordings/Trial<N>_<YYYYMMDD_HHMMSS>/`.
   * **CrashSoft Dummy Trigger (Hardware or Software):** If the back-contact hardware trigger is active, simply arm CrashSoft beforehand. If using CrashSoft's manual **Software Trigger**, click Software Trigger right after starting `record_all_sensors.py` (within ~2–3 s, e.g., during the 1 s robot rest) — pressing `p` is **not** required for synchronization.
2. **`1.0 s`:** After capturing a 1-second resting baseline, the UR10e automatically loads and runs **`MRBE_team_project/force.urp`**.
3. **Optional live keypress markers *(not required when GSV-86 force is connected)*:**
   * **`p`** — Optional manual `PUSH_START` annotation
   * **`l`** — Optional manual `LANDED_FLOOR` annotation
   * **`q`** or **`Ctrl+C`** — Stop early anytime
4. **`10.0 s`:** Recording **auto-stops**, saves all raw files, and automatically preprocesses the EE pose (`m → mm`) and GSV force CSVs.

**Useful optional flags:**
* `-d 15` — Record for 15 seconds instead of 10 (`-d 0` = manual stop with `q`)
* `--urp MRBE_team_project/push.urp` — Run a different `.urp` program (e.g., push + auto-return)
* `--no-robot-run` — Record sensors only without moving the robot
* **Radar + Pressure Mat only (no robot/force):** `python scripts/record_radar_mat.py` *(also auto-stops at 10 s)*

---

## 4. Organize Dummy Data & Run Universal Post-Processing

Every trial gets its own self-contained folder:
```text
recordings/Trial<N>_<YYYYMMDD_HHMMSS>/
├── radar/   # Auto-filled: *_trial.npz, *_trial_meta.json
├── mat/     # Auto-filled: bed_recording_*.csv, *_imu.csv
├── force/   # Auto-filled: ee_pose_*.csv, gsv_six_axis_*.csv (+ *_processed_*.csv)
└── dummy/   # CrashSoft export (Trial<N>.xls or .csv) from the dummy PC
```

1. **Import the CrashSoft dummy file(s)** (`Trial<N>.xls` or `.csv`) into `recordings/Trial<N>_<YYYYMMDD_HHMMSS>/dummy/` (either manually or automatically with `import_dummy_data.py`):
   ```bash
   source .venv/bin/activate
   python scripts/import_dummy_data.py            # moves Trial*.xls/.csv from repo root
   # Or copy from USB/Downloads:
   python scripts/import_dummy_data.py ~/Downloads --copy
   ```
2. **Run the universal post-processing script:**
   ```bash
   source .venv/bin/activate

   # Interactive selector (choose trial number(s), 'all', or 'latest'):
   python synchronization/scripts/process_trial.py

   # Or process non-interactively:
   python synchronization/scripts/process_trial.py --latest --no-show
   python synchronization/scripts/process_trial.py --all --no-show
   python synchronization/scripts/process_trial.py recordings/Trial1_20261210_164651 --no-show
   ```
   * Auto-detects whichever sensors are present (gracefully skips missing ones).
   * Runs both the **3-sensor sync** (Radar + Dummy + Pressure Mat — automatically handles both hardware-triggered and software-triggered CrashSoft data via GSV force-guided multi-sensor cross-correlation) and **2-sensor sync** (UR10e Pose + 6-Axis Force).
   * Saves all synced archives, CSVs, JSON summaries, and PNG plots into **`synchronization/Trial<N>_<YYYYMMDD_HHMMSS>/`** and copies the PNGs into **`Image/multi_sensor/`** and **`Image/ee_force/`**.

---

## 5. Resetting the Robot Between Trials

Because `force.urp` only pushes forward and stops, return the arm before starting the next trial:
1. On the teach pendant: switch to **Local** → **Program** (`force.urp`) → tap **Waypoint 1** → **Move Here** → **press and hold Auto** until it reaches the starting position.
2. Switch back to **Remote Control**.
3. *(Optional)* Verify the starting pose from Terminal 2:
   ```bash
   ros2 run tf2_ros tf2_echo base_link tool0
   ```

---

## 6. Quick Troubleshooting

| Problem | Fix |
| :--- | :--- |
| `ping 172.16.15.9` fails | Check Ethernet cable & run `sudo ip addr add 172.16.15.100/24 dev enp0s31f6` |
| `Permission denied: '/dev/ttyACM0'` | Run `sudo usermod -aG dialout $USER && newgrp dialout` |
| `Are you connected to the Dashboard Server?` | Ensure pendant is in **Remote Control** and run `ros2 service call /dashboard_client/connect std_srvs/srv/Trigger {}` (note: `record_all_sensors.py` also reconnects automatically) |
| `Waiting for TF (base_link -> tool0)` times out | Check that Terminal 1 (`ur_control.launch.py`) is still running |
| `ModuleNotFoundError: No module named 'yaml'` | Make sure `.venv/pyvenv.cfg` has `include-system-site-packages = true` |
| Need interactive Radar or Pressure Mat replay | `python radar/scripts/replay_fall_radar.py <path/to/trial.npz>` or `python radar/scripts/replay_pressure_sensor.py -i <path/to/bed_recording.csv>` |

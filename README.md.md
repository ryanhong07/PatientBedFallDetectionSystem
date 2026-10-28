# Establishing a Standardized Patient Bed Fall Test Setup

[![TUM MIRMI](https://img.shields.io/badge/Institution-TUM%20MIRMI-blue)](https://www.mirmi.tum.de/)
[![TUM Klinikum](https://img.shields.io/badge/Partner-TUM%20University%20Hospital-green)]()
[![ROS2](https://img.shields.io/badge/ROS2-Supported-orange)](https://docs.ros.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

A standardized, repeatable hardware-in-the-loop (HIL) testbench designed to benchmark, validate, and evaluate AI-driven patient fall detection and prevention systems under controlled, reproducible laboratory conditions.

---

## 📌 Project Overview

Patient bed falls are among the most frequent and severe adverse events in hospitals, acute postoperative units, and long-term elderly care facilities. Severe consequences include traumatic brain injury (TBI), neck trauma, hip fractures, prolonged immobilization, and heightened mortality. 

While smart beds, AI-assisted computer vision, smart undersheets, and contactless radar technologies are actively being developed to predict and detect falls, their quantitative validation remains a bottleneck: **testing fall scenarios with real, vulnerable patients is neither clinically feasible nor ethically acceptable.**

This repository hosts the source code, hardware interfaces, biomechanical analysis pipelines, and evaluation routines for a standardized robotic bed-fall testbench developed jointly by **TUM MIRMI** and **TUM University Hospital**. The testbench integrates:
1. **Robotic Manipulator (Universal Robots UR10e):** Replicates consistent pushing/destabilizing trajectories with integrated force/torque feedback.
2. **Anthropomorphic Crash-Test Dummy (ATD):** Equipped with interchangeable cervical spine/neck designs (Cellbond) and multi-axis acceleration/load sensing.
3. **Synchronized Multi-Modal Fall Sensing:** Evaluates ambient, near-bed, and in-bed sensors (piezoelectric/fiber-optic mattress undersheets, mmWave radar, and wearable inertial sensors) against millimeter-accurate motion-capture ground truth (Vicon).

---

## 🏗️ System Architecture

```
                  +----------------------------------------------+
                  |         Master Hardware Synchronization       |
                  |     (Shared Hardware / Software Trigger)     |
                  +-------+--------------------+------------+----+
                          |                    |            |
                          v                    v            v
             +--------------------+   +--------------+   +--------------------+
             | Universal Robots   |   | Crash Test   |   | Benchmark Sensors  |
             | UR10e (ROS 2)      |   | Dummy (ATD)  |   | & Ground Truth     |
             +--------------------+   +--------------+   +--------------------+
             | - Custom End-Eff.  |   | - 6-DOF Head |   | - Mattress Sheet   |
             | - 6-Axis F/T Sensor|   |   Accels     |   | - mmWave Radar     |
             | - Push Trajectory  |   | - Cellbond   |   | - Wearable IMU     |
             | - Repeatability Log|   |   Neck Unit  |   | - Vicon MoCap (GT) |
             +--------------------+   +--------------+   +--------------------+
                          \                    |                    /
                           \                   v                   /
                            +-------------------------------------+
                            | Joint Data Analysis & Evaluation   |
                            | - Biomechanics: HIC, $a_{res}$, Neck|
                            | - Detection: Latency, Sensitivity  |
                            | - Bed-Exit Early Warning Lead Time  |
                            +-------------------------------------+
```

---

## 👥 Work Packages & Team Structure

This project is executed across three tightly coupled modules:

### 1. Robotics & Automated Test System (`/robotics`)
* **Robot Hardware:** Universal Robots UR10e robotic arm running on **ROS 2**.
* **Actuation & End-Effector:** Design and fabrication of an end-effector tailored for reproducible pushing, destabilization, and roll-out trajectories.
* **Force Feedback:** Integration of external force-torque (F/T) sensing to monitor push forces and establish the moment of contact disengagement.
* **Trigger Synchronization:** Hardware/software synchronization pipeline interfacing ROS 2 with the dummy's acquisition software (**Messring CrashSoft**).
* **Validation:** Quantitative repeatability assessment across $N$ identical fall triggers.

### 2. Medical & Biomechanical Assessment (`/biomechanics`)
* **Biofidelic Modeling:** Crash-test dummy setup with modular cervical spine/neck designs (in collaboration with **Cellbond**).
* **Kinematic & Impact Tracking:** Head and neck acceleration profiles during the free-fall, descent, and ground-impact phases.
* **Injury Risk Metrics:**
  * **Head Injury Criterion ($HIC_{15}$ / $HIC_{36}$):**
    $$HIC = \max_{t_1, t_2} \left[ (t_2 - t_1) \left( \frac{1}{t_2 - t_1} \int_{t_1}^{t_2} a(t) \, dt \right)^{2.5} \right]$$
  * Resultant acceleration peaks ($\max |a_{res}|$) and neck load/moment tolerance thresholds ($N_{ij}$).
* **Clinical Fall Taxonomy:** Modeling typical clinical bed-fall scenarios (passive roll-outs, unassisted sit-to-stand egress buckling, sideways pelvic landing).

### 3. Sensor Benchmarking & Data Analytics (`/sensors`)
* **Evaluated Sensor Modalities:**
  * **Smart Mattress Undersheet:** Center of pressure (COP) displacement, perimeter load shifts, and bed-exit state tracking.
  * **Contactless mmWave Radar:** Micro-Doppler tracking of bed-exit and fall trajectory profiles without optical privacy concerns.
  * **Wearable Inertial Sensor:** Pelvis/chest acceleration and angular velocity thresholds.
* **Ground Truth Setup:** High-frequency optical motion capture (**Vicon**) tracking 3D spatial markers on the dummy, bed frame, and robotic end-effector.
* **Benchmark Metrics:** Early warning lead time ($t_{warning} - t_{exit}$), detection sensitivity, false alarm immunity during ADLs (Activities of Daily Living, such as tossing and sitting), and classification accuracy.

---

## 📁 Repository Structure

```plaintext
├── docs/                      # Schematics, test protocols, wiring diagrams
├── cad/                       # CAD models (UR10e end-effector, sensor mounts, adaptors)
├── robotics/                  # WP1: ROS 2 packages for UR10e motion & triggering
│   ├── ur10e_controller/      # Custom trajectory nodes and safety limit checkers
│   ├── ft_sensor_driver/      # Driver and filtering nodes for 6-axis F/T sensor
│   └── sync_trigger/          # Messring CrashSoft trigger scripts & sync services
├── biomechanics/              # WP2: Biomechanical evaluation & data processing
│   ├── data_import/           # CrashSoft ASCII / CSV parsing utilities
│   ├── injury_metrics/        # HIC, Nij, peak g computation algorithms
│   └── notebooks/             # Jupyter notebooks for impact analysis
├── sensors/                   # WP3: Fall detection sensor drivers & analytics
│   ├── mattress_undersheet/   # Pressure distribution and COP extraction
│   ├── radar_sensor/          # Radar point-cloud and velocity processing
│   ├── wearable/              # IMU telemetry and threshold classifiers
│   └── vicon_gt/              # Vicon DataStream SDK bridge for ground truth logging
├── config/                    # System-wide configuration files (bed dimensions, IP addresses)
├── scripts/                   # Automated data collection & end-to-end evaluation scripts
└── README.md
```

---

## 🚀 Getting Started

### Prerequisites

* **Operating System:** Ubuntu 22.04 LTS (Jammy Jellyfish)
* **Middleware:** [ROS 2 Iron / Humble](https://docs.ros.org/)
* **Languages & Environments:** Python 3.10+, C++17
* **Toolchains & Packages:**
  * `universal_robots_ros2_driver`
  * Messring CrashSoft API / Hardware Trigger Line
  * Vicon DataStream SDK (v1.12+)

### Workspace Installation

```bash
# Clone the repository
git clone https://github.com/<your-org>/patient-bed-fall-testbench.git
cd patient-bed-fall-testbench

# Initialize ROS 2 workspace dependencies
mkdir -p ros_ws/src
ln -s $(pwd)/robotics ros_ws/src/
cd ros_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# Build the ROS 2 packages
colcon build --symlink-install
source install/setup.bash
```

### Python Analytics Environment

```bash
# Set up virtual environment for biomechanics and sensor benchmarking
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

---

## 🔄 Standard Test Run Execution

1. **Power & Hardware Safety Check:** Ensure the bed safety barriers, emergency-stop triggers, and dummy tether/landing mats are configured.
2. **Launch Sensor & MoCap Nodes:**
   ```bash
   ros2 launch vicon_gt vicon_stream.launch.py
   ros2 launch sensors sensor_benchmark.launch.py
   ```
3. **Arm Robot & Await Shared Sync Trigger:**
   ```bash
   ros2 launch ur10e_controller push_trajectory.launch.py scenario:=sideways_roll
   ```
4. **Trigger Fall Simulation:**
   Executing the trigger initiates synchronized data streaming across CrashSoft (dummy sensors), ROS 2 (F/T sensor + UR10e trajectory), and the benchmark sensor logging nodes.

---

## 📄 Documentation & Academic Reports

Each work package maintains dedicated technical documentation and reproducible test protocols in `/docs`. Final internship reports (~15 pages each) covering:
* Robotics CAD, trajectory repeatability, and F/T controller implementations
* Biomechanical neck comparison and HIC impact correlations
* Sensor latency, sensitivity, and ground-truth validation matrices

---

## 🤝 Project Partners & Supervision

* **TUM MIRMI** — Munich Institute of Robotics and Machine Intelligence, Technical University of Munich
* **TUM University Hospital** — Klinikum rechts der Isar, Technical University of Munich
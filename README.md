# Patient Bed Fall Detection System

Standardized multi-modal patient bed-fall testbench (joint project between **TUM MIRMI** and **TUM University Hospital**), combining:
* **Ceiling-Mounted 60 GHz FMCW Radar** — Infineon BGT60TR13C (1 TX, 3 RX antennas, 20 Hz)
* **BedGuard Pressure Undersheet + Under-Mattress IMUs** — 20-pixel resistive pressure mat (~10 Hz) + 2× LSM6DS3TR-C 6-axis IMUs (12.5 Hz)
* **Crash-Test Dummy (MESSRING CrashSoft M=BUS)** — Internal triaxial accelerometers & neck load cells (20 kHz ground truth)
* **Universal Robots UR10e** — Repeatable fall induction from a hospital bed

---

## 📖 Quick Documentation Links
* **Installation, Recording & Replay Commands**: [`Setup_instruction/README.md`](Setup_instruction/README.md)
* **Multi-Sensor Synchronization, Math & Chart Guide**: [`synced_recordings/README.md`](synced_recordings/README.md)
* **Radar Signal Processing Walkthrough (Raw Cube $\to$ MTI Energy)**: [`scripts/README.md`](scripts/README.md)

---

## 📂 Repository Directory Overview

| Directory | Purpose |
| :--- | :--- |
| **[`Setup_instruction/`](Setup_instruction/README.md)** | First-time Python/SDK installation, live recording instructions (`record_fall_radar.py`), and replay/sync commands. |
| **[`scripts/`](scripts/README.md)** | Main Python scripts for live recording (`record_fall_radar.py`), offline radar/pressure replay (`replay_fall_radar.py`, `replay_pressure_sensor.py`), and multi-sensor synchronization (`sync_dummy_radar.py`), plus the radar signal processing guide. |
| **[`helpers/`](helpers/)** | Core signal-processing modules (`DopplerAlgo.py`, `DistanceAlgo.py`, `fft_spectrum.py`) and data loaders (`crashsoft_loader.py`, `pressure_loader.py`). |
| **[`radar_recordings/`](radar_recordings/)** | **Raw Radar Data** — Unprocessed 4D IF ADC cubes (`*_trial.npz`, shape `[N_frames, 3, 64, 128]`) and hardware/event metadata (`*_meta.json`). |
| **[`mat_recordings/`](mat_recordings/)** | **Raw Pressure Mat & Bed IMU Data** — 20-pixel pressure streams (`bed_recording_*.csv`) and companion 12.5 Hz 6-axis IMU logs (`*_imu.csv`). |
| **[`dummy_recording/`](dummy_recording/)** | **Raw Dummy Ground Truth** — 20 kHz CrashSoft M=BUS accelerometer, force, and torque exports (`.xls` / `.csv` / ISO-MME) relative to back contact trigger $T_0 = 0\text{ s}$. |
| **[`synced_recordings/`](synced_recordings/README.md)** | **Processed & Aligned Outputs** — Time-synchronized multi-sensor datasets (`*_synced.npz`), alignment metadata (`*_sync.json`), verification plots (`*_sync.png`), and full methodology documentation. |
| **[`Image/`](Image/)** | Latest synchronization summary plots (`*_sync.png`) and testbench setup photos. |
| **[`PressureSensor/`](PressureSensor/PlottingScriptTUM/README.md)** | BedGuard live GUI visualizer (`oob_plotter.py`), serial drivers, and hardware user manual. |
| **[`RadarSensor/`](RadarSensor/README.md)** | Technical notes on the Infineon BGT60TR13C 60 GHz FMCW radar hardware and principles. |
| **[`ROS2_UR10/`](ROS2_UR10/README.md)** | UR10e ROS2 driver setup, calibration config, and robot control notes. |
| **[`hardware/`](hardware/)** | 3D CAD models (`Sensor_case.SLDPRT`, `.STL`, `.3mf`) for the ceiling-mounted radar enclosure. |
| **[`Documents/`](Documents/)** & **[`Journal/`](Journal/)** | Project specifications, radar tutorial slides, and literature review papers. |

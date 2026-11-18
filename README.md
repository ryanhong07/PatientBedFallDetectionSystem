# Patient Bed Fall Detection System

Standardized multi-modal patient bed-fall testbench (joint project between **TUM MIRMI** and **TUM University Hospital**), combining:
* **Ceiling-Mounted 60 GHz FMCW Radar** — Infineon BGT60TR13C (1 TX, 3 RX antennas, 20 Hz)
* **BedGuard Pressure Undersheet + Under-Mattress IMUs** — 20-pixel resistive pressure mat (~10 Hz) + 2× LSM6DS3TR-C 6-axis IMUs (12.5 Hz)
* **Crash-Test Dummy (MESSRING CrashSoft M=BUS)** — Internal triaxial accelerometers & neck load cells (20 kHz ground truth)
* **Universal Robots UR10e** — Repeatable fall induction from a hospital bed

---

## 📖 Quick Documentation Links
* **Installation, Recording & Replay Commands**: [`setup_instruction/README.md`](setup_instruction/README.md)
* **Multi-Sensor Synchronization, Math & Chart Guide**: [`synchronization/synced_recordings/README.md`](synchronization/synced_recordings/README.md)
* **Radar Signal Processing Walkthrough (Raw Cube $\to$ MTI Energy)**: [`radar/scripts/README.md`](radar/scripts/README.md)

---

## 📂 Repository Directory Overview

| Directory | Purpose |
| :--- | :--- |
| **[`setup_instruction/`](setup_instruction/README.md)** | First-time Python/SDK installation (`requirements.txt`), live recording instructions (`record_fall_radar.py`), and replay/sync commands. |
| **[`radar/`](radar/scripts/README.md)** | Radar acquisition & analysis scripts (`radar/scripts/`), radar signal processing guide (`radar/scripts/README.md`), and the Infineon Radar SDK (`radar/radar_sdk/`). |
| **[`recordings/`](recordings/)** | **All Raw Sensor Data** organized by modality:<br>• `recordings/radar_recordings/` — Unprocessed 4D IF ADC cubes (`*_trial.npz`) + metadata (`*_meta.json`)<br>• `recordings/mat_recordings/` — 20-pixel pressure streams (`bed_recording_*.csv`) + 12.5 Hz IMUs (`*_imu.csv`)<br>• `recordings/dummy_recording/` — 20 kHz CrashSoft dummy exports (`.xls` / `.csv` / ISO-MME) |
| **[`synchronization/`](synchronization/synced_recordings/README.md)** | **Synchronization Pipeline & Outputs** — `sync_dummy_radar.py` and `synchronization/synced_recordings/` (`*_synced.npz`, `*_sync.json`, `*_sync.png`, and full methodology documentation). |
| **[`helpers/`](helpers/)** | Shared signal-processing modules (`DopplerAlgo.py`, `DistanceAlgo.py`, `fft_spectrum.py`) and data loaders (`crashsoft_loader.py`, `pressure_loader.py`). |
| **[`image/`](image/)** | Latest synchronization summary plots (`*_sync.png`) and testbench setup photos. |
| **[`pressure_sensor/`](pressure_sensor/PlottingScriptTUM/README.md)** | BedGuard live GUI visualizer (`oob_plotter.py`), serial drivers, and hardware user manual. |
| **[`ros2_ur10/`](ros2_ur10/README.md)** | UR10e ROS2 driver setup, calibration config, and robot control notes. |
| **[`hardware/`](hardware/)** | 3D CAD models (`Sensor_case.SLDPRT`, `.STL`, `.3mf`) for the ceiling-mounted radar enclosure. |
| **[`documents/`](documents/)** & **[`journal/`](journal/)** | Project specifications, radar tutorial slides, and literature review papers. |

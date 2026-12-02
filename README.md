# Patient Bed Fall Detection System

Standardized multi-sensor patient bed-fall testbench (**TUM MIRMI × TUM University Hospital**).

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
| **[`scripts/`](scripts/)** | Main live recorders:<br>• `record_all_sensors.py` — 4-sensor recorder + auto UR10e push (10 s auto-stop)<br>• `record_radar_mat.py` — Radar + Pressure Mat recorder (10 s auto-stop) |
| **[`recordings/`](recordings/)** | Raw data organized **one folder per trial** (`recordings/<YYYYMMDD_HHMMSS>/{radar,mat,force,dummy}/`), plus older legacy folders. |
| **[`synchronization/`](synchronization/README.md)** | Universal runner (`process_trial.py`), sync scripts (`sync_dummy_radar.py`, `sync_ee_force.py`), and per-trial outputs (`synchronization/<YYYYMMDD_HHMMSS>/`). |
| **[`Image/`](Image/)** | Latest generated synchronization PNG plots and testbench photos. |
| **[`helpers/`](helpers/)** | Shared signal processing (`DopplerAlgo.py`, `DistanceAlgo.py`, `fft_spectrum.py`) and data loaders (`crashsoft_loader.py`, `pressure_loader.py`). |
| **[`radar/`](radar/)** | Radar replay/visualization scripts (`replay_fall_radar.py`, `replay_pressure_sensor.py`) and original reference recorder. |
| **[`pressure_sensor/`](pressure_sensor/PlottingScriptTUM/README.md)** | BedGuard live 4×5 heatmap GUI (`oob_plotter.py`) and hardware manual. |
| **[`hardware/`](hardware/)** | 3D CAD models for the ceiling radar case and robot/sensor flanges. |
| **[`documents/`](documents/)** & **[`journal/`](journal/)** | Project specifications, slides, and reference papers. |

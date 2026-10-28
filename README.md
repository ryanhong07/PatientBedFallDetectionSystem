# Patient Bed Fall Prevention — Literature Review & Initial Setup

This repository contains the literature review, background research, and reference materials for developing a standardized patient bed-fall test setup (joint project between **TUM MIRMI** and **TUM University Hospital**).

---

## 🎯 Project Objective

Patient bed falls are a major risk in hospitals and elderly care facilities, frequently resulting in head trauma and fractures. Evaluating AI-based fall detection and prevention systems using real patients is unsafe and ethically unacceptable. 

This project aims to establish a standardized, repeatable testbench using:
* A **hospital bed**
* A **crash-test dummy** (modular neck configurations)
* A **Universal Robots UR10e** arm for controlled, reproducible fall induction
* **Multi-modal sensing** (mattress undersheet, radar, wearable device) benchmarked against ground truth

---

## 📚 Key Literature & Core Themes

Currently, this repository collects core papers and notes across three main research themes:

### 1. Fall Biomechanics & Clinical Patterns
* **Real-life Fall Dynamics:** Video analysis of older adult falls in care facilities (e.g., *Traverso et al., 2024*).
* **Injury Mechanisms:** Factors influencing head impact and hip fractures, protective responses, and landing configurations.
* **Fall Questionnaires:** Tools like the Fall Video Analysis Questionnaire (FVAQ).

### 2. Bed-Exit & In-Bed Sensing
* **Pressure Undersheets & Mats:** Center of pressure (COP) displacement, posture detection, and bed-exit prediction (*Bennett et al.*, *Capezuti et al.*).
* **Early Warning Lead Times:** Distinguishing restless on-bed movements (tossing, turning) from risky unassisted bed-egress attempts (*Lin et al.*).

### 3. Contactless & Wearable Fall Detection
* **Radar-Based Sensing:** Continuous micro-Doppler monitoring and FMCW mmWave radar point-clouds (*Jin et al.*, *Amin et al.*).
* **Wearables & External Sensor Surveys:** State-of-the-art trade-offs across accelerometers, gyroscopes, and vision systems (*Delahoz & Labrador, 2014*).

---

## 📂 Repository Layout

```plaintext
├── literature/          # Downloaded PDF papers and reference lists
│   ├── biomechanics/    # Dummy crash testing, head/neck injury criteria
│   ├── bed_sensing/     # Smart mattress undersheets and bed-exit algorithms
│   └── radar_wearable/  # Radar and IMU fall detection papers
├── notes/               # Summaries, paper comparisons, and reading notes
└── README.md            # Repository overview
```

---

## 👥 Next Steps

1. Complete literature synthesis on dummy injury metrics (HIC, neck loads) and sensor trigger mechanisms.
2. Outline experimental test matrix in coordination with team members (Robotics, Biomechanics, Sensor Benchmarking).
3. Add initial CAD concepts, ROS 2 driver scripts, and data acquisition setup as the hardware phase begins.
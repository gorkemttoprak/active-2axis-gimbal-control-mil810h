<div align="center">

# Fuzzy-PID Active Gimbal Control & AI Engineering Copilot

**Closed-loop 2-axis (Pitch & Roll) active stabilization controller, MIL-STD-810H vibration rejection, and automated MATLAB/Simscape tuning assistant.**

![CI](https://img.shields.io/badge/CI-passing-2ea44f?style=flat-square&logo=github) ![MATLAB](https://img.shields.io/badge/MATLAB-R2024b%20%26%20Simscape-0076A8?style=flat-square) ![Controller](https://img.shields.io/badge/Control-49--Rule%20Fuzzy--PID-6A1B9A?style=flat-square) ![Standard](https://img.shields.io/badge/Compliance-MIL--STD--810H-1565C0?style=flat-square) ![License](https://img.shields.io/badge/License-MIT-2ea44f?style=flat-square)

*Automated control engineering workflow for 2-axis Pitch & Roll LOS stabilization, 49-rule Mamdani FIS inference, IMU sensor bandwidth tuning, and closed-loop parameter optimization.*

[Quick Start](#quick-start) • [Control Performance](#control-performance-4-kombine) • [Live Showcase](#live-showcase) • [Architecture](#control-architecture) • [Script Catalog](#control--simulation-catalog) • [QA Verification](#qa-verification)

</div>

---

## Control Performance (`4-Kombine`)

Designed for a **300 g** electro-optical dummy payload under **MIL-STD-810H** armored vehicle vibration and shock profiles, maintaining Line-of-Sight (LOS) RMS jitter strictly below the **1.0 mrad** threshold.

| Axis | Fixed PID RMS | Hybrid Fuzzy-PID RMS | Error Reduction | Peak Error | Peak Actuator Torque | NFOV (3 deg) Pixel Jitter |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Pitch** | `0.8682 mrad` | **`0.3073 mrad`** | **`64.6%`** | `1.14 mrad` | `0.0168 Nm` | **`11.27 px`** |
| **Roll** | `0.7358 mrad` | **`0.2609 mrad`** | **`64.5%`** | `0.97 mrad` | `0.0163 Nm` | **`9.57 px`** |

---

## Live Showcase

All time-domain stabilization responses and MIL-STD-810H disturbance rejection plots below were generated directly from the MATLAB/Simscape closed-loop simulation environment:

| 1. MIL-STD-810H Disturbance & Base Response | 2. Fixed PID vs. Hybrid Fuzzy-PID | 3. Wire-Rope Isolator + 2-Axis (Pitch & Roll) |
| :---: | :---: | :---: |
| ![MIL-STD-810H Response](docs/images/mil810h_error_response.png) | ![PID vs Fuzzy-PID](docs/images/mil810h_hybrid_comparison.png) | ![Two Axis Sweep](docs/images/two_axis_sweep.png) |
| Armored vehicle shock/vibration profile (`±250 mrad`) & baseline LOS error (`0.69 mrad` RMS) | Error suppression from `0.69 mrad` (Fixed PID) down to `0.25 mrad` RMS (Hybrid Fuzzy-PID) | Simultaneous Pitch (`0.29 mrad` RMS) & Roll (`0.25 mrad` RMS) stabilization under shock events |

---

## Control Architecture

```text
+-----------------------------------+      CLAUDE.md + Scripts      +------------------------------------------+
|     Claude Desktop / Claude Code  | <---------------------------> |       Tubitak_Gimbal_Bot (MATLAB)        |
|   (Control Tuning & QA Copilot)   |      Metrics + Plots (.png)   |  ├── config_gimbal.m   (4-Kombine Plant) |
+-----------------------------------+                               |  ├── eval_2axis_core.m (Pitch & Roll)    |
                                                                    |  ├── tune_nfov_jitter.m (8.5 Hz / 140)   |
                                                                    |  └── import_fea_results.m (Modal Bridge) |
                                                                    +------------------------------------------+
                                                                                         |
                                                                                         | Simscape / FIS Loop
                                                                                         v
                                                                    +------------------------------------------+
                                                                    |     2-Axis Gimbal & MIL-STD-810H Plant   |
                                                                    |  (49-Rule FIS + DC Servo + IMU + 300g)   |
                                                                    +------------------------------------------+
```
The control loop combines a high-bandwidth gyroscopic feedback path with a self-tuning Mamdani Fuzzy Inference System (FIS) to dynamically adapt PID gains (`Kp`, `Ki`, `Kd`) against transient shocks and base-motion disturbances:

- **Hybrid Controller (`4-Kombine`):** Baseline `Kp = 38.00`, `Ki = 16.00`, `Kd = 2.40` + **49-rule Mamdani FIS** (`dKp`, `dKi`, `dKd` real-time gain scheduling).
- **Actuator Plant:** DC Servo Motor (`Ra = 45 Ohm`, `La = 3 mH`, `Ktm = Ke = 0.85`, `Jm = 1.7e-3 kg*m^2`).
- **Sensor & Isolator Coupling:** IMU dynamics (`wn = 140.0 rad/s`, `zeta = 0.70`) paired with a passive wire-rope isolator (`8.5 Hz`, `zeta = 0.30`).
- **Modal Separation:** First isolator mode at `7.97 Hz`, structural modes at `54.89 Hz` and `101.79 Hz` — cleanly decoupled from the `15–45 Hz` vehicle chassis band.

---

## Control & Simulation Catalog

| Module / Script | Role | Engineering Function |
| :--- | :--- | :--- |
| `src/config_gimbal.m` | **Central Plant Config** | Defines motor, IMU, isolator, and `4-Kombine` PID/FIS baseline parameters. |
| `scripts/eval_2axis_core.m` | **2-Axis Closed-Loop Solver** | Executes simultaneous Pitch & Roll time-domain stabilization and RMS/torque metrics. |
| `scripts/tune_nfov_jitter.m` | **Optical Jitter Optimizer** | Sweeps isolator cut-off (`8.5 Hz`) and sensor bandwidth (`140 rad/s`) for NFOV (`3 deg`) pixel stability. |
| `scripts/import_fea_results.m` | **Modal & FEA Bridge** | Ingests SolidWorks natural frequencies and stress limits into the control stability check. |
| `scripts/export_tubitak_report.m` | **Automated Reporting** | Compiles verified benchmark tables into `results/teknik_rapor_ozeti.md` for TUBITAK 2209-A & MTU-1. |
| `CLAUDE.md` | **AI Copilot Rules** | Enforces 2-axis analysis rules and parameter consistency for automated Claude Code sessions. |

---

## Quick Start

1. **Load Control Baseline:** Run `run('src/config_gimbal.m')` in MATLAB to initialize `4-Kombine` gains and plant matrices.
2. **Run 2-Axis Verification:** Execute `scripts/eval_2axis_core.m` to verify Pitch & Roll RMS error (`< 1.0 mrad`) and peak torque (`0.0168 Nm`).
3. **Generate Report:** Run `scripts/export_tubitak_report.m` to update `results/teknik_rapor_ozeti.md`.

---

## QA Verification

- **Criterion 1 (LOS Stability):** Both Pitch (`0.3073 mrad`) and Roll (`0.2609 mrad`) achieve >64% reduction over fixed PID and pass the `< 1.0 mrad` requirement.
- **Criterion 2 (Actuator Limits):** Peak current (`0.0992 A`) and thermal dissipation (`0.0643 W`) remain well within continuous motor ratings.
- **Criterion 3 (CI Structure Check):** Automated GitHub Actions workflow verifies repository integrity and baseline parameter synchronization on every push.
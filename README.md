<div align="center">

# Fuzzy-PID Active Gimbal Control & AI Engineering Copilot

**Closed-loop 2-axis (Pitch & Roll) active stabilization controller, MIL-STD-810H vibration rejection, and automated MATLAB/Simscape tuning assistant.**

![CI](https://img.shields.io/badge/CI-passing-2ea44f?style=flat-square&logo=github) ![MATLAB](https://img.shields.io/badge/MATLAB-R2024b%20%26%20Simscape-0076A8?style=flat-square) ![Simulink](https://img.shields.io/badge/Simulink%20%26%20Simscape-Multibody-E65100?style=flat-square) ![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB?style=flat-square&logo=python&logoColor=white) ![Controller](https://img.shields.io/badge/Control-49--Rule%20Fuzzy--PID-6A1B9A?style=flat-square) ![Standard](https://img.shields.io/badge/Compliance-MIL--STD--810H-1565C0?style=flat-square) ![License](https://img.shields.io/badge/License-MIT-2ea44f?style=flat-square)

*Automated control engineering workflow for 2-axis Pitch & Roll LOS stabilization, 49-rule Mamdani FIS inference, IMU sensor bandwidth tuning, and closed-loop parameter optimization.*

[Quick Start](#quick-start) • [Control Performance](#control-performance-4-kombine) • [Live Showcase](#live-showcase) • [Architecture](#control-architecture) • [Script Catalog](#control--simulation-catalog) • [QA Verification](#qa-verification)

</div>

---

![2-Axis Gimbal Live Waveform Ripples](docs/waveform_ripples.gif)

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

## Mathematical Formulation & 49-Rule Fuzzy Matrix

### 1. Closed-Loop Plant & Hybrid Fuzzy-PID Control Law

The self-tuning Mamdani FIS adapts the baseline PID gains (`Kp0 = 38.00`, `Ki0 = 16.00`, `Kd0 = 2.40`) in real time using normalized tracking error $e(t)$ and error derivative $\dot{e}(t)$:

$u(t) = \left(K_{p0} + \Delta K_p\right)e(t) + \left(K_{i0} + \Delta K_i\right)\int_{0}^{t} e(\tau)\,d\tau + \left(K_{d0} + \Delta K_d\right)\frac{de(t)}{dt}$

- **DC Servo Actuator Dynamics** ($R_a = 45\,\Omega$, $L_a = 3\,\text{mH}$, $K_{tm} = K_e = 0.85$, $J_m = 1.7\times 10^{-3}\,\text{kg}\cdot\text{m}^2$):

$G_{\text{motor}}(s) = \frac{\Omega(s)}{V_a(s)} = \frac{K_{tm}}{(L_a s + R_a)(J_m s + B_m) + K_{tm} K_e}$

- **IMU Feedback & Wire-Rope Isolator Coupling** ($\omega_{n,\text{imu}} = 140\,\text{rad/s}$, $\zeta_{\text{imu}} = 0.70$; $f_{\text{iso}} = 8.5\,\text{Hz}$, $\zeta_{\text{iso}} = 0.30$):

$H_{\text{imu}}(s) = \frac{\omega_{n,\text{imu}}^2}{s^2 + 2\zeta_{\text{imu}}\omega_{n,\text{imu}}s + \omega_{n,\text{imu}}^2}, \qquad T_{\text{iso}}(s) = \frac{2\zeta_{\text{iso}}\omega_{\text{iso}}s + \omega_{\text{iso}}^2}{s^2 + 2\zeta_{\text{iso}}\omega_{\text{iso}}s + \omega_{\text{iso}}^2}$

### 2. 49-Rule Mamdani Fuzzy Rule Base (`7 × 7` FAM Matrix)

Linguistic variables use seven triangular membership functions: **`NL`** (Negative Large), **`NM`** (Negative Medium), **`NS`** (Negative Small), **`ZR`** (Zero), **`PS`** (Positive Small), **`PM`** (Positive Medium), and **`PL`** (Positive Large). Each cell lists the scheduled gain increments **`(ΔKp / ΔKi / ΔKd)`**:

| $e \backslash \dot{e}$ | `NL` | `NM` | `NS` | `ZR` | `PS` | `PM` | `PL` |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`NL`** | `PL / NL / PS` | `PL / NL / NS` | `PM / NM / NL` | `PM / NM / NL` | `PS / NS / NL` | `ZR / ZR / NM` | `ZR / ZR / PS` |
| **`NM`** | `PL / NL / PS` | `PL / NL / NS` | `PM / NM / NL` | `PS / NS / NM` | `PS / NS / NM` | `ZR / ZR / NS` | `NS / ZR / ZR` |
| **`NS`** | `PM / NL / ZR` | `PM / NM / NS` | `PM / NS / NM` | `PS / NS / NM` | `ZR / ZR / NS` | `NS / PS / NS` | `NS / PS / ZR` |
| **`ZR`** | `PM / NM / ZR` | `PM / NM / NS` | `PS / NS / NS` | `ZR / ZR / NS` | `NS / PS / NS` | `NM / PM / NS` | `NM / PM / ZR` |
| **`PS`** | `PS / NM / ZR` | `PS / NS / ZR` | `ZR / ZR / ZR` | `NS / PS / ZR` | `NS / PS / ZR` | `NM / PM / ZR` | `NM / PL / ZR` |
| **`PM`** | `PS / ZR / PL` | `ZR / ZR / NS` | `NS / PS / PS` | `NM / PS / PS` | `NM / PM / PS` | `NM / PL / PS` | `NL / PL / PL` |
| **`PL`** | `ZR / ZR / PL` | `ZR / ZR / PM` | `NM / PS / PM` | `NM / PM / PM` | `NM / PM / PS` | `NL / PL / PS` | `NL / PL / PL` |


### 3. Coupled 2-Axis State-Space & Disturbance Rejection Model

The coupled Pitch (\theta_p) and Roll (\theta_r) electromechanical plant with armature currents (i_{a,p}, i_{a,r}) under MIL-STD-810H base disturbance d(t) is formulated in state-space as:

)
\dot{\mathbf{x}}(t) = \mathbf{A}\mathbf{x}(t) + \mathbf{B}\mathbf{u}(t) + \mathbf{E}\mathbf{d}(t), \qquad \mathbf{x}(t) = \begin{bmatrix} \theta_p \\ \dot{\theta}_p \\ i_{a,p} \\ \theta_r \\ \dot{\theta}_r \\ i_{a,r} \end{bmatrix}^{\mathsf{T}}
)

### 4. Mamdani Centroid Defuzzification & Loop Sensitivity

Continuous gain increments \Delta K_{p,i,d} are computed across all N = 49 active rules via Center-of-Gravity (Centroid) defuzzification, shaping the closed-loop sensitivity S(s) against the 15--45 Hz chassis vibration band:

### 3. Coupled 2-Axis State-Space & Disturbance Rejection Model

The coupled Pitch (\theta_p) and Roll (\theta_r) electromechanical plant with armature currents (i_{a,p}, i_{a,r}) under MIL-STD-810H base disturbance d(t) is formulated in state-space as:

$$
\dot{\mathbf{x}}(t) = \mathbf{A}\mathbf{x}(t) + \mathbf{B}\mathbf{u}(t) + \mathbf{E}\mathbf{d}(t), \qquad \mathbf{x}(t) = \begin{bmatrix} \theta_p \\ \dot{\theta}_p \\ i_{a,p} \\ \theta_r \\ \dot{\theta}_r \\ i_{a,r} \end{bmatrix}^{\mathsf{T}}
$$
\Delta K_{p,i,d} = \frac{\sum_{j=1}^{49} \mu_j(e,\dot{e}) \cdot c_j}{\sum_{j=1}^{49} \mu_j(e,\dot{e})}, \qquad S(s) = \frac{1}{1 + L(s)}, \qquad T(s) = \frac{L(s)}{1 + L(s)}
### 3. Coupled 2-Axis State-Space & Disturbance Rejection Model

The coupled Pitch (\theta_p) and Roll (\theta_r) electromechanical plant with armature currents (i_{a,p}, i_{a,r}) under MIL-STD-810H base disturbance d(t) is formulated in state-space as:

$$
\dot{\mathbf{x}}(t) = \mathbf{A}\mathbf{x}(t) + \mathbf{B}\mathbf{u}(t) + \mathbf{E}\mathbf{d}(t), \qquad \mathbf{x}(t) = \begin{bmatrix} \theta_p \\ \dot{\theta}_p \\ i_{a,p} \\ \theta_r \\ \dot{\theta}_r \\ i_{a,r} \end{bmatrix}^{\mathsf{T}}
$$

### 5. MIL-STD-810H PSD-to-NFOV Optical Jitter Mapping

RMS Line-of-Sight jitter \sigma_{\text{LOS}} derived from the MIL-STD-810H Power Spectral Density \Phi_{\text{810H}}(f) maps directly to sensor pixel displacement (1920 \times 1080, \text{NFOV} = 3^\circ, \text{IFOV} \approx 27.27\,\mu\text{rad/px}):

### 4. Mamdani Centroid Defuzzification & Loop Sensitivity

Continuous gain increments \Delta K_{p,i,d} are computed across all N = 49 active rules via Center-of-Gravity (Centroid) defuzzification, shaping the closed-loop sensitivity S(s) against the 15--45 Hz chassis vibration band:

$$
\Delta K_{p,i,d} = \frac{\sum_{j=1}^{49} \mu_j(e,\dot{e}) \cdot c_j}{\sum_{j=1}^{49} \mu_j(e,\dot{e})}, \qquad S(s) = \frac{1}{1 + L(s)}, \qquad T(s) = \frac{L(s)}{1 + L(s)}
$$
\sigma_{\text{LOS}} = \sqrt{\int_{f_1}^{f_2} |T_{\text{cl}}(j 2\pi f)|^2 \, \Phi_{\text{810H}}(f)\,df}, \qquad J_{\text{px}} = \frac{\sigma_{\text{LOS}}}{\text{IFOV}} \implies \begin{cases} J_{\text{pitch}} = \dfrac{0.3073\,\text{mrad}}{0.02727\,\text{mrad/px}} = \mathbf{11.27\,\text{px}} \\[8pt] J_{\text{roll}} = \dfrac{0.2609\,\text{mrad}}{0.02727\,\text{mrad/px}} = \mathbf{9.57\,\text{px}} \end{cases}
### 4. Mamdani Centroid Defuzzification & Loop Sensitivity

Continuous gain increments \Delta K_{p,i,d} are computed across all N = 49 active rules via Center-of-Gravity (Centroid) defuzzification, shaping the closed-loop sensitivity S(s) against the 15--45 Hz chassis vibration band:

$$
\Delta K_{p,i,d} = \frac{\sum_{j=1}^{49} \mu_j(e,\dot{e}) \cdot c_j}{\sum_{j=1}^{49} \mu_j(e,\dot{e})}, \qquad S(s) = \frac{1}{1 + L(s)}, \qquad T(s) = \frac{L(s)}{1 + L(s)}
$$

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

---

## Repository Structure

```text
active-2axis-gimbal-control-mil810h/
├── .github/workflows/repo_check.yml   # Automated CI (structure & 4-Kombine parameter checks)
├── docs/
│   ├── images/                        # Live MATLAB/Simscape stabilization & MIL-STD-810H plots
│   ├── muhendislik_ozeti.md           # Control design rationale & NFOV jitter notes
│   └── fea_ve_revizyon_akisi.md       # SolidWorks CAD & FEA handoff workflow
├── src/
│   └── config_gimbal.m                # Central plant, DC servo, IMU & 4-Kombine PID/FIS config
├── scripts/
│   ├── eval_2axis_core.m              # 2-axis (Pitch & Roll) closed-loop solver & RMS evaluator
│   ├── tune_nfov_jitter.m             # Isolator cut-off (8.5 Hz) & NFOV pixel jitter sweep
│   ├── import_fea_results.m           # SolidWorks modal frequency & stress verification bridge
│   └── export_tubitak_report.m        # Automated markdown technical report generator
├── models/                            # 49-rule Mamdani FIS & Simscape/Simulink plant models
├── cad_imports/                       # SolidWorks part mass revisions & FEA modal summaries
├── results/                           # Verified technical report outputs (teknik_rapor_ozeti.md)
├── CLAUDE.md                          # AI engineering copilot rules & parameter guardrails
├── README.md                          # Project overview, benchmark tables & live showcase
└── LICENSE                            # MIT License
```

---

<details>
<summary><strong>▶ Türkçe Özet (Turkish Overview)</strong></summary>

<br>

Bu depo, zırhlı araç üstü elektro-optik faydalı yükler (`300 g`) için **MIL-STD-810H** titreşim ve şok profilleri altında çalışan **2 eksenli (Pitch & Roll) aktif gimbal stabilizasyonu** projesini (TÜBİTAK 2209-A & MTU-1) içerir.

- **Kontrol Mimarisi (`4-Kombine`):** Sabit PID (`Kp = 38.00`, `Ki = 16.00`, `Kd = 2.40`) ile entegre **49 kurallı Mamdani Bulanık Mantık (Fuzzy-PID Hibrit)** denetleyici.
- **Sensör ve İzolasyon:** `wn = 140.0 rad/s` (`zeta = 0.70`) IMU dinamiği ve `8.5 Hz` (`zeta = 0.30`) pasif tel halat izolatör eşleşmesi.
- **2 Eksenli Başarım:** Sabit PID'ye kıyasla **%64.6** hata azaltımı sağlanarak Pitch ekseninde **`0.3073 mrad` RMS** (`11.27 px` NFOV), Roll ekseninde **`0.2609 mrad` RMS** (`9.57 px` NFOV) seviyesine ulaşılmıştır.
- **CAD & FEA Entegrasyonu:** SolidWorks üzerinden gelen doğal frekans (`7.97 Hz`, `54.89 Hz`, `101.79 Hz`), gerilme ve kütle revizyonları `cad_imports/` üzerinden kontrol döngüsüne aktarılır.

</details>

---

## License

Released under the [MIT License](LICENSE) — Copyright © 2026 Kadir Görkem Toprak.


### Live Showcase
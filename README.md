# Two-axis gimbal stabilization

**v1.1-rc1** · MATLAB R2025b · Pitch and roll · 300 g nominal payload · Simulation

How much does the mount reduce line-of-sight error, and what does fuzzy control add? We replayed one base motion with three noise records across six configurations. **Adding isolation to fixed PID reduced RMS error by 75.69% in pitch and 75.74% in roll.** Fixed PID retained the lowest mean RMS among the three controllers with isolation.

[![Animated pitch and roll errors during the first burst. The moving dot follows the line of sight.](docs/figures/motion.gif)](docs/figures/motion.png)

The dot follows the same instant on both traces. The animation slows down 200 ms of the first burst in the Mamdani simulation. [Still frame](docs/figures/motion.png) · [Türkçe rapor](results/teknik_rapor_ozeti.md) · [Run data](results/metrics.csv) · [Equations and checks](docs/experiments.md)

## What changes during a burst?

| Input motion | Effect of the mount | Controller effort |
|:---:|:---:|:---:|
| [![Pitch input over five seconds](docs/figures/base.png)](docs/figures/base.png) | [![Fixed PID pitch error with and without isolation](docs/figures/mount.png)](docs/figures/mount.png) | [![Pitch motor torque with PID and Mamdani](docs/figures/torque.png)](docs/figures/torque.png) |
| Two bursts at **1.50 s** and **3.25 s** interrupt the 24 and 37 Hz tones. | With fixed PID, peak pitch error falls from **19.87** to **5.31 mrad**. | With isolation, peak pitch torque rises from **21.18** to **33.69 mN·m** with Mamdani. |

All three panels use **seed 42**. The centre and right panels zoom in on the first burst. Peak values come from the full evaluation intervals.

## Frequency response

[![Pitch power spectral density above the fixed PID sensitivity curves for pitch and roll](docs/figures/frequency.png)](docs/figures/frequency.png)

In the highlighted **15–45 Hz** band, pitch attenuation was **12.290 dB** for fixed PID and **12.295 dB** for Mamdani with isolation. The two spectra nearly overlap. The lower panel shows the continuous fixed PID model with independent axes. Its phase margins are **56.36°** in pitch and **55.87°** in roll.

## Six configurations, three noise records

The same input and noise reach all six configurations within a seed. Each entry is the mean of three RMS errors in mrad over **0.5 ≤ t < 5 s**, with seeds 42, 73 and 101.

| Controller | Isolation off | Pitch | Roll | Isolation on | Pitch | Roll |
|:---|:---:|---:|---:|:---:|---:|---:|
| Fixed PID | A | 4.52699 | 3.82746 | B | **1.10059** | **0.92871** |
| Mamdani PID | C | 4.59404 | 3.86863 | D | 1.10449 | 0.92981 |
| Sugeno PID | E | 4.58693 | 3.86866 | F | 1.11619 | 0.93972 |

**The 1 mrad objective remains open.** Case D passed on roll in all three runs and exceeded the limit on pitch in all three. The numerical regression tests passed.

Comparing D with B, Mamdani reduced the mean pitch peak by **2.80%** while increasing mean peak torque by **59.18%**. The [separate mechanical study](docs/model_karsilastirmasi.md) also tests a fixed connection, a free shaft and a 1 mrad initial offset. Those tests show how much the result depends on the assumed mechanics.

## What happens when the disturbance grows?

[![Five amplitude levels with the same sensor noise. The right plot shows the pitch RMS difference from fixed PID.](docs/figures/amplitude.png)](docs/figures/amplitude.png)

We scaled the base motion from **0.50× to 1.50×** and kept the recorded sensor noise unchanged. At 0.75×, case D reached 0.837 mrad in pitch and 0.698 mrad in roll. At 1.00×, pitch crossed 1 mrad. Fixed PID had the lowest pitch RMS at all five sampled levels. [15 simulation runs](results/amplitude_sweep.csv) · [Recorded synthetic input](data/replay42.csv)

## Inside the 49-rule Mamdani controller

[![Three maps of proportional, integral and derivative gain changes versus error and filtered error rate](docs/figures/gains.png)](docs/figures/gains.png)

Each point gives the change applied to a baseline gain. The horizontal axis is the measured error and the vertical axis is its filtered rate. The maps come directly from the [exported rules](results/scheduler_mamdani.fis). The renderer independently checks all three gain histories on both axes against the saved simulation.

The model adds the transmitted base angle to the motor's relative angle. For a small-angle input, the linear isolator has the transfer function

```math
T_{\mathrm{iso}}(s)=\frac{2\zeta\omega_n s+\omega_n^2}{s^2+2\zeta\omega_n s+\omega_n^2},\qquad \omega_n=2\pi(8.5)\ \mathrm{rad/s},\qquad \zeta=0.30.
```

[Motor and feedback equations](docs/experiments.md) · [Model assumptions in Turkish](docs/muhendislik_ozeti.md) · [Rule tables](src/build_gimbal_fis.m)

## Reproduce the experiments

Run these from the project root in MATLAB or GNU Octave.

```matlab
report = run_gimbal();                  % Six cases, three seeds, numerical tests
sweep = run_amplitude_study();          % Five amplitudes, fixed replay noise
direction = Gimbal_Yon_Testi();          % Symmetry and fixed-mount checks
mechanics = Gimbal_Model_Karsilastir();  % Alternative mechanical assumptions
```

The first call also works as a standalone terminal command.

```shell
matlab -batch "run_gimbal"
```

The numerical benchmark uses base MATLAB functions. The optional CAD import needs Simscape Multibody. Local runs replace the numerical files in `results/`. MATLAB and Octave can generate different noise for a given seed. The amplitude study reuses the published samples across engines. See [how to regenerate the graphics](docs/experiments.md) and the [numerical tests](tests/test_gimbal.m).

## Scope and history

This is an academic simulation with synthetic excitation. Mechanical design, CAD correlation, finite-element analysis and hardware testing are pending. The SLX file is a preliminary example. The repository name is historical and the results do not establish MIL-STD-810H compliance.

[Original revision](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/tree/d547a15b0f3cbfc71816bae9555cfa1c59d6dc4e) · [Archived plots](archive/README.md) · [CAD and FEA inputs](docs/fea_ve_revizyon_akisi.md) · [MIT license](LICENSE)

**Kadir Görkem Toprak**

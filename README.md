# Two-axis gimbal stabilization

**[Explore v1.1](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/tree/v1.1#readme)** · [Download the v1.1 source](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/archive/refs/tags/v1.1.zip) · [MATLAB test run](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/actions/runs/51521358060) · [Türkçe teknik rapor](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/results/teknik_rapor_ozeti.md)

How much camera motion can a passive mount absorb, and what does fuzzy control add? In this simulation, adding isolation to fixed PID reduced line-of-sight RMS error by **75.69% in pitch** and **75.74% in roll**. With the same mount, fixed PID had the lowest mean RMS among the three controllers.

[![Simulated pitch and roll through the first vibration burst. The left panel tracks the line of sight and the right panel shows both axes over time.](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/motion.gif)](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/motion.png)

*The moving dot follows the line of sight over 200 ms. The two curves show the same instant in pitch and roll. Mamdani PID with isolation, noise seed 42.*

> **Use [v1.1](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/releases/tag/v1.1) to reproduce these figures.** The files on `main` preserve the earlier model. The new benchmark runs each controller in its own feedback loop and separates the effect of isolation from the effect of gain scheduling. [How the method changed](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/archive/README.md)

## One burst, three measurements

| Base motion | Effect of isolation | Controller effort |
|:---:|:---:|:---:|
| [![Five-second pitch input](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/base.png)](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/base.png) | [![Fixed PID with and without isolation](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/mount.png)](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/mount.png) | [![Pitch motor torque for fixed PID and Mamdani PID](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/torque.png)](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/torque.png) |
| A 24 Hz tone and a 37 Hz tone are interrupted by bursts at **1.50 s** and **3.25 s**. | With fixed PID, peak pitch error falls from **19.87** to **5.31 mrad**. | With isolation, peak pitch torque rises from **21.18** to **33.69 mN·m** when switching from fixed PID to Mamdani. |

The plots use the same noise record. The centre and right plots zoom in on the first burst. The peak values cover the full evaluation intervals.

## Six configurations, three noise records

We replayed one synthetic base motion with three sensor-noise records in MATLAB R2025b. Within each record, all six configurations received identical inputs. The table reports mean RMS line-of-sight error in **mrad**, from 0.5 s up to 5 s.

| Controller | Pitch · isolation off | Roll · isolation off | Pitch · isolation on | Roll · isolation on |
|:---|---:|---:|---:|---:|
| Fixed PID | 4.52699 | 3.82746 | **1.10059** | **0.92871** |
| Mamdani PID | 4.59404 | 3.86863 | 1.10449 | 0.92981 |
| Sugeno PID | 4.58693 | 3.86866 | 1.11619 | 0.93972 |

- **Peak error and torque.** With isolation, Mamdani lowered mean peak pitch error by 2.80% relative to fixed PID and increased mean peak pitch torque by 59.18%.
- **Tracking objective.** With isolation, Mamdani stayed below 1 mrad RMS on roll in all three runs. Pitch exceeded the threshold in all three.
- **Numerical checks.** The [MATLAB checks](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/actions/runs/51521358060) passed. They cover motor dynamics, delay, saturation, spectral scaling and solver convergence.

[All 36 axis measurements](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/results/metrics.csv) · [Test code](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/tests/test_gimbal.m) · [Alternative mechanical assumptions](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/docs/model_karsilastirmasi.md)

## Frequency response

The linear isolator transmits base motion with a frequency-dependent gain. Its natural frequency is 8.5 Hz and its damping ratio is 0.30.

```math
T_{\mathrm{iso}}(s)=\frac{2\zeta \omega_n s+\omega_n^2}{s^2+2\zeta\omega_n s+\omega_n^2}, \qquad \omega_n=2\pi(8.5)\ \mathrm{rad/s}.
```

[![Pitch power spectra above fixed PID sensitivity for the two axes. The shaded region spans 15 to 45 Hz.](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/frequency.png)](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/frequency.png)

Across **15–45 Hz**, pitch attenuation was 12.290 dB for fixed PID and 12.295 dB for Mamdani with isolation and seed 42. The two spectra nearly overlap. The lower panel shows a continuous fixed PID reference with independent axes.

## Disturbance amplitude and fuzzy control

[![Five base-motion levels with the same sensor noise. The right panel shows pitch RMS relative to fixed PID.](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/amplitude.png)](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/amplitude.png)

The [15-run amplitude study](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/results/amplitude_sweep.csv) scales both base angles from 0.50× to 1.50× while keeping the recorded sensor noise fixed. At 0.75×, the isolated Mamdani controller met the RMS objective on both axes. At 1.00×, pitch exceeded it.

[![Proportional, integral and derivative gain adjustments for the 49-rule Mamdani controller](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/gains.png)](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/raw/b900cd433b69c4180e8792e8789389fa9b61cf06/docs/figures/gains.png)

Each map shows how measured error and its filtered rate change one PID gain. Inspect the [49-rule tables](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/src/build_gimbal_fis.m) or the [motor equations, control law and convergence tests](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/docs/experiments.md).

## Reproduce the benchmark

[Download and extract the v1.1 ZIP](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/archive/refs/tags/v1.1.zip) or clone the tagged release in a terminal.

```shell
git clone --branch v1.1 --single-branch https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h.git gimbal-v1.1
```

Open the extracted or cloned folder containing `run_gimbal.m` in MATLAB or GNU Octave. Run the following commands from that folder.

```matlab
report = run_gimbal();
sweep = run_amplitude_study();
```

The first command generates the benchmark and report in `results/`. MATLAB and Octave can produce different random sequences for the same seed. The second command uses the same published input samples in both engines. [Reproduction guide](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/docs/experiments.md)

## Scope and version history

The model uses synthetic excitation, a nominal 300 g payload and a linear isolator. Mechanical design, finite-element correlation and physical testing are pending. The Simulink file is a preliminary example. These simulations do not establish MIL-STD-810H compliance.

- **[v1.1](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/releases/tag/v1.1)** preserves the numerical study identified as `v1.1-rc1` in the MATLAB output. Use this release for current comparisons.
- **[v1.0.0](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/releases/tag/v1.0.0)** preserves the original baseline. The [previous README](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/d547a15b0f3cbfc71816bae9555cfa1c59d6dc4e/README.md) and [method note](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/archive/README.md) explain the historical figures. Some earlier plots scale a fixed-PID trace, so their reported reductions should be treated as illustrative.

<details>
<summary><strong>Türkçe özet</strong></summary>

İki eksenli gimbal modelinde pasif izolasyonun ve denetleyici seçiminin görüş hattı hatasına etkisini ayrı ayrı inceledik. Aynı hareket ve gürültü kayıtlarıyla sabit PID, Mamdani ve Sugeno denetleyicilerini karşılaştırdık. İzolasyonlu deneylerde en düşük ortalama RMS hatasını sabit PID verdi. Mamdani, Pitch ekseninde tepe hatasını düşürürken daha yüksek tepe torku gerektirdi.

Güncel deneyleri çalıştırmak için [v1.1 kaynak paketini](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/archive/refs/tags/v1.1.zip) kullanın. [Teknik rapor](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/results/teknik_rapor_ozeti.md) · [Model varsayımları](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/docs/muhendislik_ozeti.md) · [Mekanik karşılaştırma](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/docs/model_karsilastirmasi.md)

</details>

[MIT license](https://github.com/gorkemttoprak/active-2axis-gimbal-control-mil810h/blob/v1.1/LICENSE) · Copyright © 2026 Kadir Görkem Toprak

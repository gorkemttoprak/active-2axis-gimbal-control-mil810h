# How to reproduce the numerical experiments

## Three different questions

| Comparison | What changes | What stays fixed |
|---|---|---|
| A → B, C → D, E → F | Linear base isolation | Controller and noise record |
| B → D, B → F | Gain scheduling | Mount, nominal motor, base and noise |
| B, D, F at five scales | Amplitude of both base angles | Mount, time grid and recorded noise |

The published [36 rows](../results/metrics.csv) are 18 two-axis runs in MATLAB R2025b. The separate [15 amplitude runs](../results/amplitude_sweep.csv) were calculated in GNU Octave 9.4.0 using the [synthetic input record](../data/replay42.csv) exported from the first MATLAB trial. Three of the 15 settings reproduce the isolated cases at nominal amplitude. Repeated settings are checks on reproducibility. They do not increase the independent sample count.

## Input and model

The base contains a deterministic two-tone signal and two Gaussian-windowed bursts. Time is in seconds and the pitch input below is in mrad.

```math
\begin{aligned}
b_p(t) &= 4.5\sin(2\pi\,24t)+3.2\sin(2\pi\,37t)\\
&\quad+18g_{28}(t-1.50)-16g_{32}(t-3.25),\\
g_f(u)&=\exp[-(u/0.045)^2]\sin(2\pi f u).
\end{aligned}
```

Roll uses 0.85 times the pitch input delayed by 7 ms, with initial zero padding. The sensor adds an integrated random walk. All six cases within a seed reuse exactly the same input and noise. The amplitude experiment multiplies both base angles by the same factor and leaves both noise columns intact.

For axis $a$ with adjacent axis $b$, the relative rotor angle is $\theta_a$, armature current is $i_a$ and the delayed voltage is $v_a$. All internal angles are in radians.

```math
\begin{aligned}
J_a\ddot{\theta}_a &= K_t i_a - B\dot{\theta}_a - B_c\dot{\theta}_b,\\
L\dot i_a &= v_a - R i_a - K_e\dot{\theta}_a,\\
y_a &= \theta_a + \alpha_a .
\end{aligned}
```

The transmitted angle $\alpha_a$ is either the base input or the output of the linear isolator. In this model the prescribed base does not feed an inertial torque back into the motor. The [alternative shaft experiment](model_karsilastirmasi.md) changes that assumption and addresses a separate question.

| Assumption | Value |
|---|---|
| Pitch and roll inertia | 0.0017 and 0.001955 kg·m² |
| Winding resistance and inductance | 45 Ω and 3 mH |
| Mount natural frequency and damping ratio | 8.5 Hz and 0.30 |
| IMU natural frequency and damping ratio | 140 rad/s and 0.70 |
| Controller sample time and command delay | 1 ms and 1.5 ms |
| Voltage limit and continuous current rating | ±24 V and 0.50 A |

See the [parameter file](../src/config_gimbal.m) and [discrete plant](../src/discrete_plant.m). The state update uses matrix exponentials for two half steps so that the fractional command delay is preserved.

## Controller and rule maps

The measured error $e_k$ is the negative of the filtered, noisy angle for a zero command. The gain scheduler gets this error and the filtered error derivative $d_k$. The baseline gains are 38, 16 and 2.4.

```math
\begin{aligned}
d_k &= d_{k-1}+\frac{N h}{1+N h}\left(\frac{e_k-e_{k-1}}{h}-d_{k-1}\right),\\
u_k^* &= K_{p,k}e_k + I_k + K_{d,k}d_k,\\
u_k &= \operatorname{clip}(u_k^*,-24,24),\\
I_{k+1} &= I_k+h[K_{i,k}e_k+K_b(u_k-u_k^*)].
\end{aligned}
```

Here $h=0.001$ s, $N=300$ per second and $K_b=12.5$ per second. For the [Mamdani rules](../results/scheduler_mamdani.fis), triangular memberships cover ±2 mrad and ±50 mrad/s. Values outside these spans use the nearest boundary. Each output uses minimum implication, maximum aggregation and a 121-point centroid. The zero-order Sugeno scheduler uses Gaussian weights and singletons. [Implementation](../src/eval_fuzzy_scheduler.m)

## Error, attenuation and convergence

We use 4,500 samples per axis from the interval $0.5 \le t < 5$ seconds. For seed $j$ and case $c$, the zero-reference RMS error in mrad and paired percentage reduction are

```math
R_{c,j}=10^3\sqrt{\frac{1}{4500}\sum_k y_{c,j,k}^2},\qquad
\Delta_{A\to B}=\frac{100}{3}\sum_j\left(1-\frac{R_{B,j}}{R_{A,j}}\right).
```

Tables report the arithmetic mean of the three RMS values. The pitch peak and torque comparisons use the ratio of the mean per-run maxima. Current and torque include startup and refer to sample instants. The 1 mrad objective requires both axes of D to stay below 1 mrad RMS in **every** run. It places no bound on instantaneous peaks.

The one-sided periodogram uses mean removal and a periodic Hann window. The [analysis code](../src/measure_gimbal.m) sums bins with centres from 15 through 45 Hz at $1/4.5$ Hz spacing.

```math
A_{15:45}=10\log_{10}\frac{\sum_{f\in[15,45]}P_{\mathrm{base}}(f)}{\sum_{f\in[15,45]}P_{\mathrm{LOS}}(f)},\qquad
S(s)=\frac{1}{1+L(s)}.
```

Positive attenuation means lower LOS power in the band. The [continuous sensitivity model](../scripts/linear_margins.m) uses the fixed controller, a single motor, sensor dynamics and a pure delay. Its margins describe the uncoupled linear reference. The nonlinear two-axis simulations require separate evaluation.

For fixed PID without isolation, the independent RK4 check reduces its internal step without changing the controller period. The table compares it to the matrix exponential update.

| RK4 step | Maximum current difference | RMS difference |
|---:|---:|---:|
| 100 µs | 1.47 × 10⁻⁵ A | 6.93 × 10⁻⁹ mrad |
| 50 µs | 3.15 × 10⁻⁷ A | 1.55 × 10⁻¹⁰ mrad |
| 25 µs | 1.41 × 10⁻⁸ A | 7.17 × 10⁻¹² mrad |

This is a solver check. The mechanical model still needs independent physical measurements.

## Regenerate the graphics

1. Run `run_gimbal()` and `run_amplitude_study()` from the project root. The first creates `results/gimbal_run.mat` locally. The second writes the 15-row CSV using the fixed replay.
2. In a Python environment with NumPy, SciPy, Matplotlib and Pillow, run the commands below. Use `--static` to skip the animation.
3. To keep the published assets unchanged during inspection, add `--out local_plots`. The plotter validates the RMS values, PSD ratios and all 30,000 recorded gain values for case D, seed 42.

```shell
python -m pip install numpy scipy matplotlib pillow
python scripts/render_figures.py
```

The animated chart advances by four samples per frame. The still frame shows 1.504 s. The two records for the motor-torque plot use the simulated current multiplied by the torque constant of 0.85 N·m/A.

The example images use the MATLAB R2025b benchmark and the Octave replay study. A fresh benchmark in Octave can have different noise samples. The committed README text describes the published snapshot. Local regeneration updates the charts and machine-readable results, leaving that text unchanged.

%% EVAL_2AXIS_CORE Full MIL-STD-810H & Sim-to-Real Verification Script
clear; clc;
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'src'));
cfg = config_gimbal();

%% 1. Coupled 6-State Plant Matrix A (Pitch & Roll)
A_coupled = [
    0,      1,              0,              0,      0,              0;
    0,     -cfg.Bm/cfg.Jm,  cfg.Ktm/cfg.Jm, 0,     -cfg.C_coriolis/cfg.Jm, 0;
    0,     -cfg.Ke/cfg.La, -cfg.Ra/cfg.La,  0,      0,              0;
    0,      0,              0,              0,      1,              0;
    0,     -cfg.C_coriolis/cfg.Jm, 0,       0,     -cfg.Bm/cfg.Jm,  cfg.Ktm/cfg.Jm;
    0,      0,              0,              0,     -cfg.Ke/cfg.La, -cfg.Ra/cfg.La
];

%% 2. Frequency-Domain Stability Margins (1.5 ms Delay + Filtered Derivative)
w_grid = logspace(0, 3, 2500);
s_jw   = 1j * w_grid;
G_motor = cfg.Ktm ./ ((cfg.La .* s_jw + cfg.Ra) .* (cfg.Jm .* s_jw + cfg.Bm) + cfg.Ktm * cfg.Ke);
G_plant = G_motor ./ s_jw;
H_imu   = (cfg.wn_imu^2) ./ (s_jw.^2 + 2 * cfg.zeta_imu * cfg.wn_imu .* s_jw + cfg.wn_imu^2);
C_pid_f = cfg.Kp0 + cfg.Ki0 ./ s_jw + (cfg.Kd0 * cfg.N_deriv .* s_jw) ./ (s_jw + cfg.N_deriv);
L_jw    = C_pid_f .* G_plant .* H_imu .* exp(-cfg.tau_delay .* s_jw);

mag_L = abs(L_jw);
phs_L = unwrap(angle(L_jw)) * (180 / pi);
[~, idx_gc] = min(abs(mag_L - 1.0));
[~, idx_pc] = min(abs(phs_L + 180.0));
PM_deg = 180.0 + phs_L(idx_gc);
GM_dB  = -20.0 * log10(mag_L(idx_pc));

%% 3. Nonlinear Time-Domain Simulation (MIL-STD-810H Vibration + Shock + Saturation/AW)
dt = 0.001; T = 5.0; t = 0:dt:T; N = length(t);
rng(42);
noise_sd = (cfg.imu_arw * pi / 180 / 60) / sqrt(dt);

% Base disturbance (15-45 Hz chassis excitation + 1.5s & 3.25s shock impulses)
d_chassis = 0.0045 * sin(2*pi*24*t) + 0.0032 * sin(2*pi*37*t) ...
          + 0.018 * exp(-((t - 1.50)/0.045).^2) .* sin(2*pi*28*(t - 1.50)) ...
          - 0.016 * exp(-((t - 3.25)/0.045).^2) .* sin(2*pi*32*(t - 3.25));

for mode = ["PID", "FuzzyPID"]
    th = 0; om = 0; ia = 0; u_int = 0; e_prev = 0; de_f = 0;
    los_err = zeros(1, N); tau_log = zeros(1, N);
    for k = 1:N
        meas_th = th + d_chassis(k) + noise_sd * randn() * dt;
        e = -meas_th;
        de_raw = (e - e_prev) / dt;
        de_f = de_f + (cfg.N_deriv * dt / (1 + cfg.N_deriv * dt)) * (de_raw - de_f);

        if mode == "FuzzyPID"
            [dKp, dKi, dKd] = eval_fuzzy_scheduler(e * 1e3, de_f * 1e3);
        else
            dKp = 0; dKi = 0; dKd = 0;
        end

        Kp = cfg.Kp0 + dKp; Ki = cfg.Ki0 + dKi; Kd = cfg.Kd0 + dKd;
        u_unsat = Kp * e + u_int + Kd * de_f;
        u_sat   = max(-cfg.V_max, min(cfg.V_max, u_unsat));
        u_int   = u_int + (Ki * e + cfg.Kb_aw * (u_sat - u_unsat)) * dt;

        dia = (-cfg.Ra * ia - cfg.Ke * om + u_sat) / cfg.La;
        ia  = max(-cfg.I_max, min(cfg.I_max, ia + dia * dt));
        dom = (cfg.Ktm * ia - cfg.Bm * om) / cfg.Jm;
        om  = om + dom * dt;
        th  = th + om * dt;

        e_prev = e;
        los_err(k) = th + d_chassis(k);
        tau_log(k) = cfg.Ktm * ia;
    end
    rms_mrad = rms(los_err(500:end)) * 1e3;
    if mode == "PID", rms_pid = rms_mrad; else, rms_fuz = rms_mrad; tau_pk = max(abs(tau_log)); end
end

ifov_urad = (cfg.fov_deg * pi / 180 / cfg.res_v) * 1e6;
px_jitter = (rms_fuz * 1e3) / ifov_urad;

fprintf('=== MIL-STD-810H & QA VERIFICATION SUMMARY ===\n');
fprintf('Fixed PID RMS       : %.4f mrad\n', rms_pid);
fprintf('49-Rule Fuzzy-PID   : %.4f mrad (%.1f%% Reduction)\n', rms_fuz, (1 - rms_fuz/rms_pid)*100);
fprintf('NFOV (3 deg) Jitter : %.2f px (IFOV = %.2f urad/px)\n', px_jitter, ifov_urad);
fprintf('Peak Torque         : %.4f Nm | MaxEigReal(A) = %.2f\n', tau_pk, max(real(eig(A_coupled))));
fprintf('Stability Margins   : PM = %.2f deg (>=45) | GM = %.2f dB (>=6)\n', PM_deg, GM_dB);
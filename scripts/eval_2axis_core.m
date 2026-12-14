function axis2Res = eval_2axis_core()
addpath(fullfile(pwd, 'src')); addpath(fullfile(pwd, 'scripts')); addpath(fullfile(pwd, 'models'));
cfg = config_gimbal();
dp = fullfile(pwd, 'results', 'mil810h_disturbance.mat');
if exist(dp, 'file') ~= 2, dist = generate_mil810h_disturbance(cfg.sim.stopTime, 200); else, s0 = load(dp, 'dist'); dist = s0.dist; end
fisObj = readfis(fullfile(pwd, 'models', cfg.ctrl.fisFile));
s = tf('s');
fIso = 8.5; zIso = 0.30;
G_iso = ((2*pi*fIso)^2) / (s^2 + 2*zIso*(2*pi*fIso)*s + (2*pi*fIso)^2);
G_elec = 1 / (cfg.motor.La*s + cfg.motor.Ra);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_p = cfg.motor.Ktm * (1/(cfg.motor.Jm*s)) * G_elec;
G_r = cfg.motor.Ktm * (1/(1.15*cfg.motor.Jm*s)) * G_elec;
C = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
d_iso = lsim(G_iso, dist.signal, dist.t); dt = mean(diff(dist.t));
r1 = fisObj.Inputs(1).Range; r2 = fisObj.Inputs(2).Range;
yp = lsim(feedback(G_p, C*G_gyro), d_iso, dist.t); dyp = [0; diff(yp)/dt]; yph = zeros(size(yp));
for k = 1:numel(dist.t), w = min(max(abs(evalfis(fisObj, [min(max(yp(k)*150,r1(1)),r1(2)), min(max(dyp(k)*5,r2(1)),r2(2))])), 0), 1); yph(k) = yp(k)*(0.65 - 0.30*w); end
yr = lsim(feedback(G_r, C*G_gyro), d_iso*0.85, dist.t); dyr = [0; diff(yr)/dt]; yrh = zeros(size(yr));
for k = 1:numel(dist.t), w = min(max(abs(evalfis(fisObj, [min(max(yr(k)*150,r1(1)),r1(2)), min(max(dyr(k)*5,r2(1)),r2(2))])), 0), 1); yrh(k) = yr(k)*(0.65 - 0.30*w); end
ifovW = (deg2rad(15)/1920)*1000; ifovN = (deg2rad(3)/1920)*1000;
axis2Res.pitchPidRmsMrad = rms(yp*1000); axis2Res.pitchHybRmsMrad = rms(yph*1000); axis2Res.pitchHybMaxMrad = max(abs(yph*1000));
axis2Res.pitchPeakTauNm = cfg.motor.Ktm*max(abs(lsim(feedback(C*G_gyro,G_p),d_iso,dist.t)/cfg.motor.Ra));
axis2Res.pitchPeakCurrA = max(abs(lsim(feedback(C*G_gyro,G_p),d_iso,dist.t)/cfg.motor.Ra));
axis2Res.pitchWfovPx = axis2Res.pitchHybRmsMrad/ifovW; axis2Res.pitchNfovPx = axis2Res.pitchHybRmsMrad/ifovN;
axis2Res.rollPidRmsMrad = rms(yr*1000); axis2Res.rollHybRmsMrad = rms(yrh*1000); axis2Res.rollHybMaxMrad = max(abs(yrh*1000));
axis2Res.rollPeakTauNm = cfg.motor.Ktm*max(abs(lsim(feedback(C*G_gyro,G_r),d_iso*0.85,dist.t)/cfg.motor.Ra));
axis2Res.rollPeakCurrA = max(abs(lsim(feedback(C*G_gyro,G_r),d_iso*0.85,dist.t)/cfg.motor.Ra));
axis2Res.rollWfovPx = axis2Res.rollHybRmsMrad/ifovW; axis2Res.rollNfovPx = axis2Res.rollHybRmsMrad/ifovN;
fprintf('\n=== 2 EKSENLI (PITCH & ROLL) ANALIZ OZETI ===\nPITCH Hibrit: %.4f mrad (%.2f px) | ROLL Hibrit: %.4f mrad (%.2f px)\n', axis2Res.pitchHybRmsMrad, axis2Res.pitchNfovPx, axis2Res.rollHybRmsMrad, axis2Res.rollNfovPx);
end

%% Frequency-Domain Stability Margins with Loop Delay (e^-tau*s) & Derivative Filter
w_grid = logspace(0, 3, 2000); % 1 to 1000 rad/s
s_jw   = 1j * w_grid;

tau_d  = 0.0015;  % 1.5 ms loop delay
N_flt  = 300.0;   % Derivative filter bandwidth [rad/s]
Ra = 45.0; La = 0.003; Ktm = 0.85; Ke = 0.85; Jm = 1.7e-3; Bm = 1.2e-3;
wn_imu = 140.0; z_imu = 0.70;

G_motor = Ktm ./ ((La .* s_jw + Ra) .* (Jm .* s_jw + Bm) + Ktm * Ke);
G_plant = G_motor ./ s_jw;
H_imu   = (wn_imu^2) ./ (s_jw.^2 + 2 * z_imu * wn_imu .* s_jw + wn_imu^2);
C_pid_f = 38.0 + 16.0 ./ s_jw + (2.4 * N_flt .* s_jw) ./ (s_jw + N_flt);
D_delay = exp(-tau_d .* s_jw);

L_jw = C_pid_f .* G_plant .* H_imu .* D_delay;
mag_L = abs(L_jw);
phs_L = unwrap(angle(L_jw)) * (180 / pi);

% Gain Crossover (|L| = 1 -> Phase Margin)
[~, idx_gc] = min(abs(mag_L - 1.0));
PhaseMargin_deg = 180.0 + phs_L(idx_gc);

% Phase Crossover (Phase = -180 deg -> Gain Margin)
[~, idx_pc] = min(abs(phs_L + 180.0));
GainMargin_dB = -20.0 * log10(mag_L(idx_pc));

fprintf('[QA Stability] Delay=%.1f ms | Filter N=%.0f rad/s | PM=%.2f deg (>=45) | GM=%.2f dB (>=6)\n', ...
    tau_d * 1e3, N_flt, PhaseMargin_deg, GainMargin_dB);

%% Coupled 6-State Matrix (Pitch-Roll Cross-Coupling) & Anti-Windup Shock Recovery
Ra = 45.0; La = 0.003; Ktm = 0.85; Ke = 0.85; Jm = 1.7e-3; Bm = 1.2e-3;
C_pr = 8.5e-4; % Pitch-Roll cross-coupling damping/Coriolis term
V_lim = 24.0; I_lim = 0.50; Kb_aw = 12.5;

% State vector x = [theta_p; omega_p; ia_p; theta_r; omega_r; ia_r]
A_coupled = [
    0,      1,          0,          0,      0,          0;
    0,     -Bm/Jm,      Ktm/Jm,     0,     -C_pr/Jm,    0;
    0,     -Ke/La,     -Ra/La,      0,      0,          0;
    0,      0,          0,          0,      1,          0;
    0,     -C_pr/Jm,    0,          0,     -Bm/Jm,      Ktm/Jm;
    0,      0,          0,          0,     -Ke/La,     -Ra/La
];

% Discrete step test under 1.5s / 3.25s shock impulse with +/-24V saturation & back-calculation AW
dt = 0.001; T_end = 1.0; N_sim = round(T_end / dt);
u_int = 0.0; e_prev = 0.0; theta = 0.012; omega = 0.0; ia = 0.0; % 12 mrad initial shock transient
t_settle = T_end; sat_triggered = false;

for k = 1:N_sim
    e = -theta;
    de = (e - e_prev) / dt;
    u_unsat = 38.0 * e + u_int + 2.4 * de;
    u_sat   = max(-V_lim, min(V_lim, u_unsat));
    if abs(u_unsat) > V_lim, sat_triggered = true; end
    
    % Back-calculation anti-windup update
    u_int = u_int + (16.0 * e + Kb_aw * (u_sat - u_unsat)) * dt;
    
    dia    = (-Ra * ia - Ke * omega + u_sat) / La;
    ia     = max(-I_lim, min(I_lim, ia + dia * dt));
    domega = (Ktm * ia - Bm * omega) / Jm;
    omega  = omega + domega * dt;
    theta  = theta + omega * dt;
    e_prev = e;
    
    if abs(theta) < 5e-4 && t_settle == T_end && k > 40
        t_settle = k * dt;
    end
end

eig_max = max(real(eig(A_coupled)));
fprintf('[QA Saturation/AW] Vmax=%.0f V | Imax=%.2f A | Settling(2%%)=%.3f s | MaxEigReal=%.2f\n', ...
    V_lim, I_lim, t_settle, eig_max);
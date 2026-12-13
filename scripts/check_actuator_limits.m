function actRes = check_actuator_limits()
% CHECK_ACTUATOR_LIMITS MIL-STD-810H sok anlarinda tepe tork, akim ve guc sinirlarini kontrol eder.
cfg = config_gimbal();
distPath = fullfile(pwd, 'results', 'mil810h_disturbance.mat');
if exist(distPath, 'file') ~= 2
    dist = generate_mil810h_disturbance(cfg.sim.stopTime, 200);
else
    loaded = load(distPath, 'dist');
    dist = loaded.dist;
end

s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (cfg.motor.Jm * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_plant = cfg.motor.Ktm * G_mech * G_elec;
C_pid = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;

% Kontrol isareti (Gerilim V) ve armatur akimi (A)
T_u = feedback(C_pid * G_gyro, G_plant);
V_cmd = lsim(T_u, dist.signal, dist.t);
I_arm = V_cmd / cfg.motor.Ra;
Tau_motor = cfg.motor.Ktm * I_arm;

% Tipik kompakt gimbal BLDC/DC eyleyici limitleri: 0.45 Nm tepe tork, 0.65 A tepe akim
tauLimit = 0.45;
currLimit = 0.65;

actRes.peakTorqueNm = max(abs(Tau_motor));
actRes.rmsTorqueNm  = rms(Tau_motor);
actRes.peakCurrentA = max(abs(I_arm));
actRes.rmsPowerW    = rms((I_arm.^2) * cfg.motor.Ra);
actRes.withinLimits = (actRes.peakTorqueNm <= tauLimit) && (actRes.peakCurrentA <= currLimit);

fprintf('\n=== EYLEYYICI TORK & AKIM DOYUM ANALIZI ===\n');
fprintf('Tepe Tork / Limit   : %.4f Nm / %.2f Nm\n', actRes.peakTorqueNm, tauLimit);
fprintf('Tepe Akim / Limit   : %.4f A  / %.2f A\n', actRes.peakCurrentA, currLimit);
fprintf('Ortalama Isil Kayip : %.4f W\n', actRes.rmsPowerW);
fprintf('Doyum Durumu        : %s\n', string(actRes.withinLimits));
end

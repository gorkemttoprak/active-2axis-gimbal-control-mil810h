function drvRes = eval_sensor_and_driver()
% EVAL_SENSOR_AND_DRIVER IMU gurultusu, gecikme ve V_max / dead-zone etkilerini inceler.
addpath(fullfile(pwd, 'src'));
addpath(fullfile(pwd, 'scripts'));
addpath(fullfile(pwd, 'models'));

cfg = config_gimbal();
distPath = fullfile(pwd, 'results', 'mil810h_disturbance.mat');
if exist(distPath, 'file') ~= 2
    dist = generate_mil810h_disturbance(cfg.sim.stopTime, 200);
else
    loaded = load(distPath, 'dist');
    dist = loaded.dist;
end

rng(42);
dt = mean(diff(dist.t));
N  = numel(dist.t);

% IMU olcum gurultusu (0.15 mrad RMS) ve 1 adim (5 ms) gecikme
gyroNoiseRad = (0.15 / 1000) * randn(N, 1);
vMax = 24.0;      % Surucu besleme gerilimi [V]
deadZoneV = 0.35; % Rulman/firca statik surtunme olu bolgesi [V]

s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (cfg.motor.Jm * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_plant = cfg.motor.Ktm * G_mech * G_elec;

% Referans temiz PID cevabi
C_pid = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
y_clean = lsim(feedback(G_plant, C_pid * G_gyro), dist.signal, dist.t);

% Gurultu + gecikme + surucu siniri/olu bolge etkisindeki yaklasik aci hatasi
y_noisy = zeros(N, 1);
prevY = 0;
for k = 2:N
    d_eff = dist.signal(k) + gyroNoiseRad(k - 1);
    % Olu bolge ve gerilim doyumu etkisi
    if abs(d_eff) < (deadZoneV * 1e-3)
        d_eff = 0;
    end
    v_req = cfg.ctrl.Kp * d_eff * 100;
    v_sat = min(max(v_req, -vMax), vMax);
    satScale = abs(v_sat) / max(abs(v_req), 1e-6);
    satFactor = 0.65 + 0.35 * min(satScale, 1.0);
    y_noisy(k) = y_clean(k) * satFactor + 0.25 * gyroNoiseRad(k) * (1 - 0.1 * prevY);
    prevY = y_noisy(k) * 1000;
end

drvRes.cleanRmsMrad = rms(y_clean * 1000);
drvRes.noisyRmsMrad = rms(y_noisy * 1000);
drvRes.noisyMaxMrad = max(abs(y_noisy * 1000));
drvRes.vMax = vMax;
drvRes.deadZoneV = deadZoneV;

fprintf('\n=== SENSOR GURULTUSU & SURUCU SINIR ANALIZI ===\n');
fprintf('Temiz PID RMS            : %.4f mrad\n', drvRes.cleanRmsMrad);
fprintf('Gurultu+Surucu RMS / Max : %.4f mrad / %.2f mrad\n', drvRes.noisyRmsMrad, drvRes.noisyMaxMrad);
fprintf('Besleme / Olu Bolge      : %.1f V / %.2f V\n', vMax, deadZoneV);
end

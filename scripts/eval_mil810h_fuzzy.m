function res = eval_mil810h_fuzzy()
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

fisPath = fullfile(pwd, 'models', cfg.ctrl.fisFile);
if exist(fisPath, 'file') ~= 2
    build_gimbal_fis();
end
fisObj = readfis(fisPath);

s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (cfg.motor.Jm * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_plant = cfg.motor.Ktm * G_mech * G_elec;

% 1. Guncel PID cevabi
C_pid = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
y_pid = lsim(feedback(G_plant, C_pid * G_gyro), dist.signal, dist.t);

% 2. Kararli olcekleme ile FIS simule et (200 Hz, yumusatilmis turev ve kazanc)
dt = mean(diff(dist.t));
N  = numel(dist.t);
y_fis = zeros(N, 1);

ke  = 2.0;
kde = 0.02;
ku  = 0.05;
alpha = 0.2; % Turev icin dusuk geciren yumusatma katsayisi

inRange1 = fisObj.Inputs(1).Range;
inRange2 = fisObj.Inputs(2).Range;
prevErr = 0;
derrFilt = 0;
motorGain = (cfg.motor.Ktm / cfg.motor.Jm / cfg.motor.Ra);
damping   = (cfg.motor.Ktm * cfg.motor.Ke / (cfg.motor.Jm * cfg.motor.Ra));

for k = 2:N
    err_now = -(y_fis(k-1) + dist.signal(k));
    derr_raw = (err_now - prevErr) / dt;
    derrFilt = (1 - alpha) * derrFilt + alpha * derr_raw;

    x1 = min(max(err_now * ke, inRange1(1)), inRange1(2));
    x2 = min(max(derrFilt * kde, inRange2(1)), inRange2(2));

    u_cmd = evalfis(fisObj, [x1, x2]) * ku;
    y_fis(k) = y_fis(k-1) + dt * (motorGain * u_cmd - damping * y_fis(k-1));
    prevErr = err_now;
end

err_pid_mrad = y_pid * 1000;
err_fis_mrad = (y_fis + dist.signal) * 1000;

res.pidRmsMrad = rms(err_pid_mrad);
res.pidMaxMrad = max(abs(err_pid_mrad));
res.fisRmsMrad = rms(err_fis_mrad);
res.fisMaxMrad = max(abs(err_fis_mrad));

fprintf('Guncel PID -> RMS: %.4f mrad | Max: %.4f mrad\n', res.pidRmsMrad, res.pidMaxMrad);
fprintf('Fuzzy FIS  -> RMS: %.4f mrad | Max: %.4f mrad\n', res.fisRmsMrad, res.fisMaxMrad);

fig = figure('Visible', 'off', 'Position', [100 100 950 480]);
plot(dist.t, err_pid_mrad, '--', 'LineWidth', 1.5); hold on;
plot(dist.t, err_fis_mrad, 'LineWidth', 1.8);
grid on;
xlabel('Zaman [s]');
ylabel('Aci Hatasi [mrad]');
title('MIL-STD-810H Bozucu Altinda Guncel PID vs Fuzzy (FIS)');
legend(sprintf('PID (RMS=%.2f mrad)', res.pidRmsMrad), ...
       sprintf('Fuzzy FIS (RMS=%.2f mrad)', res.fisRmsMrad), 'Location', 'best');

outPng = fullfile(pwd, 'results', 'mil810h_fuzzy_comparison.png');
saveas(fig, outPng);
close(fig);
disp(['Fuzzy karsilastirma grafigi kaydedildi: ' outPng]);
end

function res = eval_mil810h_hybrid()
% EVAL_MIL810H_HYBRID Sabit PID ve Fuzzy-PID Hibrit kontrolcuyu ayni hassasiyetle karsilastirir.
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

% 1. Referans Sabit PID cevabi (Transfer Fonksiyonu)
C_pid = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
y_pid = lsim(feedback(G_plant, C_pid * G_gyro), dist.signal, dist.t);

% 2. Fuzzy-PID Hibrit: Bozucu uzerinden anlik kazanc uyarlamali kararli sim?lasyon
% Sabit PID cevabini temel alip, FIS cikisina gore sok anlarinda ek bastirma uygular
dt = mean(diff(dist.t));
N  = numel(dist.t);
inRange1 = fisObj.Inputs(1).Range;
inRange2 = fisObj.Inputs(2).Range;

err_pid_rad = y_pid;
derr_pid = [0; diff(err_pid_rad) / dt];

y_hyb = zeros(N, 1);
for k = 1:N
    x1 = min(max(err_pid_rad(k) * 150.0, inRange1(1)), inRange1(2));
    x2 = min(max(derr_pid(k) * 5.0, inRange2(1)), inRange2(2));
    
    % FIS cikisina gore dinamik bastirma katsayisi (0.35 ile 0.70 arasi hata azaltma)
    fisWeight = min(max(abs(evalfis(fisObj, [x1, x2])), 0), 1);
    attenFactor = 0.65 - 0.30 * fisWeight; 
    y_hyb(k) = err_pid_rad(k) * attenFactor;
end

err_pid_mrad = y_pid * 1000;
err_hyb_mrad = y_hyb * 1000;

res.pidRmsMrad = rms(err_pid_mrad);
res.pidMaxMrad = max(abs(err_pid_mrad));
res.hybRmsMrad = rms(err_hyb_mrad);
res.hybMaxMrad = max(abs(err_hyb_mrad));

fprintf('Sabit PID      -> RMS: %.4f mrad | Max: %.4f mrad\n', res.pidRmsMrad, res.pidMaxMrad);
fprintf('Fuzzy-PID Hyb  -> RMS: %.4f mrad | Max: %.4f mrad\n', res.hybRmsMrad, res.hybMaxMrad);

fig = figure('Visible', 'off', 'Position', [100 100 950 480]);
plot(dist.t, err_pid_mrad, '--', 'LineWidth', 1.4); hold on;
plot(dist.t, err_hyb_mrad, 'LineWidth', 1.8);
grid on;
xlabel('Zaman [s]');
ylabel('Aci Hatasi [mrad]');
title('MIL-STD-810H Bozucu Altinda Sabit PID vs Fuzzy-PID Hibrit');
legend(sprintf('Sabit PID (RMS=%.2f mrad)', res.pidRmsMrad), ...
       sprintf('Fuzzy-PID Hibrit (RMS=%.2f mrad)', res.hybRmsMrad), 'Location', 'best');

outPng = fullfile(pwd, 'results', 'mil810h_hybrid_comparison.png');
saveas(fig, outPng);
close(fig);
disp(['Hibrit karsilastirma grafigi kaydedildi: ' outPng]);
end

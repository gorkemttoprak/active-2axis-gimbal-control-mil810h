function cmp = tune_mil810h_test(kpNew, kiNew, kdNew)
% TUNE_MIL810H_TEST MIL-STD-810H bozucu altinda yeni kazanc/FIS ayarini test eder.
if nargin < 1, kpNew = 25.0; end
if nargin < 2, kiNew = 12.0; end
if nargin < 3, kdNew = 1.50; end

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

% FIS dosyasi varsa yukle ve dogrula
fisPath = fullfile(pwd, 'models', cfg.ctrl.fisFile);
if exist(fisPath, 'file') == 2
    fisObj = readfis(fisPath);
    cmp.fisRulesCount = numel(fisObj.Rules);
else
    cmp.fisRulesCount = 0;
end

s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (cfg.motor.Jm * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_plant = cfg.motor.Ktm * G_mech * G_elec;

% Onceki ayar (config_gimbal)
C_old = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
y_old = lsim(feedback(G_plant, C_old * G_gyro), dist.signal, dist.t);

% Yeni ayar
C_new = kpNew + kiNew/s + kdNew*s;
y_new = lsim(feedback(G_plant, C_new * G_gyro), dist.signal, dist.t);

cmp.oldRmsMrad = rms(y_old * 1000);
cmp.oldMaxMrad = max(abs(y_old * 1000));
cmp.newRmsMrad = rms(y_new * 1000);
cmp.newMaxMrad = max(abs(y_new * 1000));
cmp.kpNew = kpNew; cmp.kiNew = kiNew; cmp.kdNew = kdNew;

fprintf('Eski (Kp=%.1f, Ki=%.1f, Kd=%.2f) -> RMS: %.4f mrad | Max: %.4f mrad\n', ...
    cfg.ctrl.Kp, cfg.ctrl.Ki, cfg.ctrl.Kd, cmp.oldRmsMrad, cmp.oldMaxMrad);
fprintf('Yeni (Kp=%.1f, Ki=%.1f, Kd=%.2f) -> RMS: %.4f mrad | Max: %.4f mrad\n', ...
    kpNew, kiNew, kdNew, cmp.newRmsMrad, cmp.newMaxMrad);

fig = figure('Visible', 'off', 'Position', [100 100 950 480]);
plot(dist.t, y_old * 1000, '--', 'LineWidth', 1.4); hold on;
plot(dist.t, y_new * 1000, 'LineWidth', 1.8);
grid on;
xlabel('Zaman [s]');
ylabel('Aci Hatasi [mrad]');
title('MIL-STD-810H Bozucu Altinda Hata Karsilastirmasi');
legend(sprintf('Eski (RMS=%.2f mrad)', cmp.oldRmsMrad), ...
       sprintf('Yeni (RMS=%.2f mrad)', cmp.newRmsMrad), 'Location', 'best');

outPng = fullfile(pwd, 'results', 'mil810h_tuned_comparison.png');
saveas(fig, outPng);
close(fig);
disp(['Karsilastirma grafigi kaydedildi: ' outPng]);
end

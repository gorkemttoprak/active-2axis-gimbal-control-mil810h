function metrics = eval_mil810h_error()
% EVAL_MIL810H_ERROR MIL-STD-810H bozucu altinda gimbal acisal hatasini olcer.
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

s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (cfg.motor.Jm * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);

% Mevcut kontrolcu transfer fonksiyonu
C_ctrl = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
G_plant = cfg.motor.Ktm * G_mech * G_elec;

% Referans (0 rad sabit bakis) ve bozucu (dist.signal) altinda cikis ve hata
sys_dist = feedback(G_plant, C_ctrl * G_gyro);
[y_dist, tOut] = lsim(sys_dist, dist.signal, dist.t);

% Aci hatasi (hedef aci 0 rad oldugundan dogrudan y_dist sapmadir)
err_rad  = y_dist;
err_mrad = err_rad * 1000;

metrics.rmsRad    = rms(err_rad);
metrics.maxRad    = max(abs(err_rad));
metrics.rmsMrad   = rms(err_mrad);
metrics.maxMrad   = max(abs(err_mrad));
metrics.t         = tOut;
metrics.errRad    = err_rad;

fprintf('MIL-STD-810H Aci Hatasi -> RMS: %.4f mrad | Max: %.4f mrad\n', metrics.rmsMrad, metrics.maxMrad);

fig = figure('Visible', 'off', 'Position', [100 100 950 500]);
subplot(2,1,1);
plot(dist.t, dist.signal * 1000, 'LineWidth', 1.4);
grid on;
ylabel('Bozucu [mrad]');
title('MIL-STD-810H Bozucu Profili ve Gimbal Acisal Hatasi');

subplot(2,1,2);
plot(tOut, err_mrad, 'LineWidth', 1.6);
grid on;
xlabel('Zaman [s]');
ylabel('Aci Hatasi [mrad]');
legend(sprintf('Hata (RMS=%.2f mrad, Max=%.2f mrad)', metrics.rmsMrad, metrics.maxMrad), 'Location', 'best');

outPng = fullfile(pwd, 'results', 'mil810h_error_response.png');
saveas(fig, outPng);
close(fig);
disp(['Hata grafigi kaydedildi: ' outPng]);
end

function plot_gimbal_tuned()
% PLOT_GIMBAL_TUNED Asiri salinimi azaltan kazanc ayariyla yeni grafik uretir.
addpath(fullfile(pwd, 'src'));
addpath(fullfile(pwd, 'scripts'));

cfg = config_gimbal();
s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (cfg.motor.Jm * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);

% Asiri ilk salinimi yumusatmak icin daha dengeli kazanc seti
Kp = 4.0; Ki = 2.0; Kd = 0.25;
C_pid = Kp + Ki/s + Kd*s;
sys_cl = feedback(C_pid * cfg.motor.Ktm * G_mech * G_elec, G_gyro);

t = 0:0.005:cfg.sim.stopTime;
[y, tOut] = step(sys_cl, t);

fig = figure('Visible', 'off', 'Position', [100 100 900 450]);
plot(tOut, y, 'LineWidth', 2); hold on;
yline(1.0, '--r', 'Referans (1 rad)');
grid on;
xlabel('Zaman [s]');
ylabel('Gimbal Acisi [rad]');
title(sprintf('Iyilestirilmis Gimbal Cevabi (Kp=%.1f, Ki=%.1f, Kd=%.2f)', Kp, Ki, Kd));
legend('Iyilestirilmis Cevap', 'Referans', 'Location', 'best');

outPng = fullfile(pwd, 'results', 'gimbal_tuned.png');
saveas(fig, outPng);
close(fig);
disp(['Yeni grafik kaydedildi: ' outPng]);
end

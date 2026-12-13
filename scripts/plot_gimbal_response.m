function plot_gimbal_response(overridePairs)
% PLOT_GIMBAL_RESPONSE Simule eder, grafigi cizer ve results/ altina kaydeder.
if nargin < 1
    overridePairs = {};
end
res = run_sim_check(overridePairs);
cfg = config_gimbal();

addpath(fullfile(pwd, 'src'));
addpath(fullfile(pwd, 'scripts'));

s = tf('s');
Kp = 14; Ki = 5; Kd = 0.9;
C_pid = Kp + Ki/s + Kd*s;
sys_cl = feedback(C_pid * cfg.motor.Ktm * res.G_mech * res.G_elec, res.G_gyro);

t = 0:0.005:cfg.sim.stopTime;
[y, tOut] = step(sys_cl, t);

fig = figure('Visible', 'off', 'Position', [100 100 900 450]);
plot(tOut, y, 'LineWidth', 2); hold on;
yline(1.0, '--r', 'Referans (1 rad)');
grid on;
xlabel('Zaman [s]');
ylabel('Gimbal Acisi [rad]');
title(sprintf('Aktif Gimbal Cevabi (Ra=%.1f Ohm, wn=%.0f rad/s)', cfg.motor.Ra, cfg.gyro.wn));
legend('Kapali Cevrim Cevabi', 'Referans', 'Location', 'best');

outPng = fullfile(pwd, 'results', 'gimbal_step_response.png');
saveas(fig, outPng);
close(fig);
disp(['Grafik kaydedildi: ' outPng]);
end

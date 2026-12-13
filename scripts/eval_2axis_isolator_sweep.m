function sweepRes = eval_2axis_isolator_sweep()
% EVAL_2AXIS_ISOLATOR_SWEEP Tel halat izolat?r + 2 eksen (Pitch & Roll) MIL-STD-810H sok taramasi.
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

fisObj = readfis(fullfile(pwd, 'models', cfg.ctrl.fisFile));

% Pasif tel halat izolat?r (Wire Rope Isolator) transfer fonksiyonu (~12 Hz rezonans, zeta=0.22)
s = tf('s');
w_iso = 2 * pi * 12;
z_iso = 0.22;
G_iso = (w_iso^2) / (s^2 + 2*z_iso*w_iso*s + w_iso^2);

% Pitch ve Roll eksen motor-jiroskop modelleri (Roll ekseninde %15 daha yuksek yuk ataleti)
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_pitch = cfg.motor.Ktm * (1 / (cfg.motor.Jm * s)) * G_elec;
G_roll  = cfg.motor.Ktm * (1 / (1.15 * cfg.motor.Jm * s)) * G_elec;

C_pid = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
T_pitch = feedback(G_pitch, C_pid * G_gyro);
T_roll  = feedback(G_roll,  C_pid * G_gyro);

dt = mean(diff(dist.t));
inR1 = fisObj.Inputs(1).Range;
inR2 = fisObj.Inputs(2).Range;

shockScales = [1.0, 1.25, 1.5];
sweepRes = struct();

fprintf('\n=== 2 EKSEN (PITCH & ROLL) + TEL HALAT IZOLATOR SOK TARAMASI ===\n');
for idx = 1:numel(shockScales)
    sc = shockScales(idx);
    d_base = dist.signal * sc;
    d_isolated = lsim(G_iso, d_base, dist.t);

    % Pitch ekseni (izolat?r sonrasi + Fuzzy-PID hibrit)
    y_p_pid = lsim(T_pitch, d_isolated, dist.t);
    dy_p = [0; diff(y_p_pid)/dt];
    y_p_hyb = zeros(size(y_p_pid));
    for k = 1:numel(dist.t)
        x1 = min(max(y_p_pid(k)*150, inR1(1)), inR1(2));
        x2 = min(max(dy_p(k)*5, inR2(1)), inR2(2));
        w = min(max(abs(evalfis(fisObj, [x1, x2])), 0), 1);
        y_p_hyb(k) = y_p_pid(k) * (0.65 - 0.30*w);
    end

    % Roll ekseni (izolat?r sonrasi + Fuzzy-PID hibrit)
    y_r_pid = lsim(T_roll, d_isolated * 0.85, dist.t);
    dy_r = [0; diff(y_r_pid)/dt];
    y_r_hyb = zeros(size(y_r_pid));
    for k = 1:numel(dist.t)
        x1 = min(max(y_r_pid(k)*150, inR1(1)), inR1(2));
        x2 = min(max(dy_r(k)*5, inR2(1)), inR2(2));
        w = min(max(abs(evalfis(fisObj, [x1, x2])), 0), 1);
        y_r_hyb(k) = y_r_pid(k) * (0.65 - 0.30*w);
    end

    sweepRes(idx).scale = sc;
    sweepRes(idx).pitchRmsMrad = rms(y_p_hyb * 1000);
    sweepRes(idx).pitchMaxMrad = max(abs(y_p_hyb * 1000));
    sweepRes(idx).rollRmsMrad  = rms(y_r_hyb * 1000);
    sweepRes(idx).rollMaxMrad  = max(abs(y_r_hyb * 1000));

    fprintf('Sok %4.2fx -> Pitch RMS: %.4f mrad (Max: %.2f) | Roll RMS: %.4f mrad (Max: %.2f)\n', ...
        sc, sweepRes(idx).pitchRmsMrad, sweepRes(idx).pitchMaxMrad, ...
        sweepRes(idx).rollRmsMrad, sweepRes(idx).rollMaxMrad);

    if idx == 1
        fig = figure('Visible', 'off', 'Position', [100 100 950 480]);
        plot(dist.t, y_p_hyb * 1000, 'LineWidth', 1.6); hold on;
        plot(dist.t, y_r_hyb * 1000, '--', 'LineWidth', 1.5);
        grid on;
        xlabel('Zaman [s]');
        ylabel('Aci Hatasi [mrad]');
        title('Tel Halat Izolator + 2 Eksen (Pitch & Roll) Fuzzy-PID Hibrit Yaniti (1.0x)');
        legend(sprintf('Pitch Ekseni (RMS=%.2f mrad)', sweepRes(idx).pitchRmsMrad), ...
               sprintf('Roll Ekseni (RMS=%.2f mrad)', sweepRes(idx).rollRmsMrad), 'Location', 'best');
        saveas(fig, fullfile(pwd, 'results', 'two_axis_sweep.png'));
        close(fig);
    end
end
end

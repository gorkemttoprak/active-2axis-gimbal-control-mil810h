function res = run_sim_check(overridePairs)
% RUN_SIM_CHECK Ilk gimbal simulasyon ve model dogrulama scripti
% Kullanim: res = run_sim_check({'motor.Ra', 45}) veya res = run_sim_check()

if nargin < 1 || isempty(overridePairs)
    status = run_bot_step();
else
    status = run_bot_step(overridePairs{:});
end
cfg = status.cfg;

% 1. Temel motor ve jiroskop transfer fonksiyonlari
s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (cfg.motor.Jm * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);

res.G_elec = G_elec;
res.G_mech = G_mech;
res.G_gyro = G_gyro;

% 2. Simulink / Simscape modeli mevcutsa calistir
modelPath = fullfile(pwd, 'models', [cfg.sim.modelName '.slx']);
if exist(modelPath, 'file') == 2
    load_system(modelPath);
    simOut = sim(cfg.sim.modelName, 'StopTime', num2str(cfg.sim.stopTime));
    res.simOut = simOut;
    res.mode   = 'Simulink/Simscape';
    disp(['Simulink modeli calistirildi: ' cfg.sim.modelName]);
else
    % Model henuz yoksa birim adim referansina karsi ornek cevabi olustur
    t = 0:0.005:cfg.sim.stopTime;
    Kp = 12; Ki = 4; Kd = 0.8;
    C_pid = Kp + Ki/s + Kd*s;
    sys_cl = feedback(C_pid * cfg.motor.Ktm * G_mech * G_elec, G_gyro);
    [y, ~] = step(sys_cl, t);
    err = 1 - y;
    res.mode       = 'TransferFunctionFallback';
    res.maxAbsErr  = max(abs(err));
    res.rmsErr     = rms(err);
    res.targetMet  = res.maxAbsErr <= cfg.sim.maxErrTarget;
    fprintf('Fallback test tamamlandi | RMS Hata: %.6f rad | Max Hata: %.6f rad\n', res.rmsErr, res.maxAbsErr);
end
end

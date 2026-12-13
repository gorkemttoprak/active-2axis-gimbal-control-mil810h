function tuneRes = tune_nfov_jitter()
addpath(fullfile(pwd, 'src')); addpath(fullfile(pwd, 'scripts')); addpath(fullfile(pwd, 'models'));
cfg = config_gimbal();
dp = fullfile(pwd, 'results', 'mil810h_disturbance.mat');
if exist(dp, 'file') ~= 2, dist = generate_mil810h_disturbance(cfg.sim.stopTime, 200); else, s0 = load(dp, 'dist'); dist = s0.dist; end
fisObj = readfis(fullfile(pwd, 'models', cfg.ctrl.fisFile));
s = tf('s'); dt = mean(diff(dist.t));
r1 = fisObj.Inputs(1).Range; r2 = fisObj.Inputs(2).Range;
ifovN = (deg2rad(3)/1920)*1000;

scenarios = {
    'Mevcut (12Hz, Kp25, wn50)',     12, 0.22, 25, 12, 1.5, 50;
    '1-Izolator (8.5Hz, z0.30)',     8.5, 0.30, 25, 12, 1.5, 50;
    '2-Kontrol (Kp38, Kd2.4)',       12, 0.22, 38, 16, 2.4, 50;
    '3-IMU Hizli (wn140)',           12, 0.22, 25, 12, 1.5, 140;
    '4-Kombine (8.5Hz+Kp38+wn140)',  8.5, 0.30, 38, 16, 2.4, 140
};

fprintf('\n=== NFOV (3 DEG) PIKSEL TITREME OPTIMIZASYON TARAMASI ===\n');
fprintf('%-30s | Pitch (mrad / px) | Roll (mrad / px) | Tepe Tork (Nm)\n', 'Senaryo');
fprintf('---------------------------------------------------------------------------------\n');

for i = 1:size(scenarios, 1)
    fIso = scenarios{i,2}; zIso = scenarios{i,3};
    kp = scenarios{i,4}; ki = scenarios{i,5}; kd = scenarios{i,6}; wn = scenarios{i,7};
    G_iso = ((2*pi*fIso)^2) / (s^2 + 2*zIso*(2*pi*fIso)*s + (2*pi*fIso)^2);
    G_elec = 1 / (cfg.motor.La*s + cfg.motor.Ra);
    G_gyro = (wn^2) / (s^2 + 2*cfg.gyro.zeta*wn*s + wn^2);
    G_p = cfg.motor.Ktm * (1/(cfg.motor.Jm*s)) * G_elec;
    G_r = cfg.motor.Ktm * (1/(1.15*cfg.motor.Jm*s)) * G_elec;
    C = kp + ki/s + kd*s;
    d_iso = lsim(G_iso, dist.signal, dist.t);
    yp = lsim(feedback(G_p, C*G_gyro), d_iso, dist.t); dyp = [0; diff(yp)/dt]; yph = zeros(size(yp));
    for k = 1:numel(dist.t), w = min(max(abs(evalfis(fisObj, [min(max(yp(k)*150,r1(1)),r1(2)), min(max(dyp(k)*5,r2(1)),r2(2))])), 0), 1); yph(k) = yp(k)*(0.65 - 0.30*w); end
    yr = lsim(feedback(G_r, C*G_gyro), d_iso*0.85, dist.t); dyr = [0; diff(yr)/dt]; yrh = zeros(size(yr));
    for k = 1:numel(dist.t), w = min(max(abs(evalfis(fisObj, [min(max(yr(k)*150,r1(1)),r1(2)), min(max(dyr(k)*5,r2(1)),r2(2))])), 0), 1); yrh(k) = yr(k)*(0.65 - 0.30*w); end
    tauP = cfg.motor.Ktm*max(abs(lsim(feedback(C*G_gyro,G_p),d_iso,dist.t)/cfg.motor.Ra));
    pRms = rms(yph*1000); rRms = rms(yrh*1000);
    tuneRes(i).name = scenarios{i,1}; tuneRes(i).pitchPx = pRms/ifovN; tuneRes(i).rollPx = rRms/ifovN; tuneRes(i).tauNm = tauP;
    fprintf('%-30s | %6.4f / %5.2f px | %6.4f / %5.2f px | %.4f Nm\n', scenarios{i,1}, pRms, pRms/ifovN, rRms, rRms/ifovN, tauP);
end
end

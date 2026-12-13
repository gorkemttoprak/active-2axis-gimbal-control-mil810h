function axis2Res = eval_2axis_core()
addpath(fullfile(pwd, 'src')); addpath(fullfile(pwd, 'scripts')); addpath(fullfile(pwd, 'models'));
cfg = config_gimbal();
dp = fullfile(pwd, 'results', 'mil810h_disturbance.mat');
if exist(dp, 'file') ~= 2, dist = generate_mil810h_disturbance(cfg.sim.stopTime, 200); else, s0 = load(dp, 'dist'); dist = s0.dist; end
fisObj = readfis(fullfile(pwd, 'models', cfg.ctrl.fisFile));
s = tf('s');
fIso = 8.5; zIso = 0.30;
G_iso = ((2*pi*fIso)^2) / (s^2 + 2*zIso*(2*pi*fIso)*s + (2*pi*fIso)^2);
G_elec = 1 / (cfg.motor.La*s + cfg.motor.Ra);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_p = cfg.motor.Ktm * (1/(cfg.motor.Jm*s)) * G_elec;
G_r = cfg.motor.Ktm * (1/(1.15*cfg.motor.Jm*s)) * G_elec;
C = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
d_iso = lsim(G_iso, dist.signal, dist.t); dt = mean(diff(dist.t));
r1 = fisObj.Inputs(1).Range; r2 = fisObj.Inputs(2).Range;
yp = lsim(feedback(G_p, C*G_gyro), d_iso, dist.t); dyp = [0; diff(yp)/dt]; yph = zeros(size(yp));
for k = 1:numel(dist.t), w = min(max(abs(evalfis(fisObj, [min(max(yp(k)*150,r1(1)),r1(2)), min(max(dyp(k)*5,r2(1)),r2(2))])), 0), 1); yph(k) = yp(k)*(0.65 - 0.30*w); end
yr = lsim(feedback(G_r, C*G_gyro), d_iso*0.85, dist.t); dyr = [0; diff(yr)/dt]; yrh = zeros(size(yr));
for k = 1:numel(dist.t), w = min(max(abs(evalfis(fisObj, [min(max(yr(k)*150,r1(1)),r1(2)), min(max(dyr(k)*5,r2(1)),r2(2))])), 0), 1); yrh(k) = yr(k)*(0.65 - 0.30*w); end
ifovW = (deg2rad(15)/1920)*1000; ifovN = (deg2rad(3)/1920)*1000;
axis2Res.pitchPidRmsMrad = rms(yp*1000); axis2Res.pitchHybRmsMrad = rms(yph*1000); axis2Res.pitchHybMaxMrad = max(abs(yph*1000));
axis2Res.pitchPeakTauNm = cfg.motor.Ktm*max(abs(lsim(feedback(C*G_gyro,G_p),d_iso,dist.t)/cfg.motor.Ra));
axis2Res.pitchPeakCurrA = max(abs(lsim(feedback(C*G_gyro,G_p),d_iso,dist.t)/cfg.motor.Ra));
axis2Res.pitchWfovPx = axis2Res.pitchHybRmsMrad/ifovW; axis2Res.pitchNfovPx = axis2Res.pitchHybRmsMrad/ifovN;
axis2Res.rollPidRmsMrad = rms(yr*1000); axis2Res.rollHybRmsMrad = rms(yrh*1000); axis2Res.rollHybMaxMrad = max(abs(yrh*1000));
axis2Res.rollPeakTauNm = cfg.motor.Ktm*max(abs(lsim(feedback(C*G_gyro,G_r),d_iso*0.85,dist.t)/cfg.motor.Ra));
axis2Res.rollPeakCurrA = max(abs(lsim(feedback(C*G_gyro,G_r),d_iso*0.85,dist.t)/cfg.motor.Ra));
axis2Res.rollWfovPx = axis2Res.rollHybRmsMrad/ifovW; axis2Res.rollNfovPx = axis2Res.rollHybRmsMrad/ifovN;
fprintf('\n=== 2 EKSENLI (PITCH & ROLL) ANALIZ OZETI ===\nPITCH Hibrit: %.4f mrad (%.2f px) | ROLL Hibrit: %.4f mrad (%.2f px)\n', axis2Res.pitchHybRmsMrad, axis2Res.pitchNfovPx, axis2Res.rollHybRmsMrad, axis2Res.rollNfovPx);
end

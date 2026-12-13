function summary = run_all_gimbal_tests()
% RUN_ALL_GIMBAL_TESTS Tum sim?lasyon ve MIL-STD-810H testlerini sirayla calistirir.
rootDir = fileparts(fileparts(mfilename('fullpath')));
cd(rootDir);
addpath(fullfile(rootDir, 'src'), fullfile(rootDir, 'scripts'), fullfile(rootDir, 'models'));

cfg = config_gimbal();
fisPath = fullfile(rootDir, 'models', cfg.ctrl.fisFile);
if exist(fisPath, 'file') ~= 2
    build_gimbal_fis();
end

plot_gimbal_response();
plot_gimbal_tuned();
generate_mil810h_disturbance(cfg.sim.stopTime, 200);
errMetrics = eval_mil810h_error();
fuzzyRes   = eval_mil810h_fuzzy();
hybRes     = eval_mil810h_hybrid();

summary.pidRmsMrad   = hybRes.pidRmsMrad;
summary.fuzzyRmsMrad = fuzzyRes.fisRmsMrad;
summary.hybRmsMrad   = hybRes.hybRmsMrad;
summary.targetMet    = summary.hybRmsMrad < (cfg.sim.maxErrTarget * 1000);

fprintf('--- OZET SONUCLAR ---\n');
fprintf('Sabit PID RMS      : %.4f mrad\n', summary.pidRmsMrad);
fprintf('Fuzzy FIS RMS      : %.4f mrad\n', summary.fuzzyRmsMrad);
fprintf('Fuzzy-PID Hibrit   : %.4f mrad (Hedef < %.2f mrad)\n', summary.hybRmsMrad, cfg.sim.maxErrTarget * 1000);
end

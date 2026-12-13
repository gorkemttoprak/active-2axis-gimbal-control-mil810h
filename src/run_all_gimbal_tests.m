function summary = run_all_gimbal_tests()
rootDir = fileparts(fileparts(mfilename('fullpath'))); cd(rootDir);
addpath(fullfile(rootDir, 'src'), fullfile(rootDir, 'scripts'), fullfile(rootDir, 'models'));
healthRes = check_project_health(); cfg = config_gimbal();
if exist(fullfile(rootDir, 'models', cfg.ctrl.fisFile), 'file') ~= 2, build_gimbal_fis(); end
plot_gimbal_response(); plot_gimbal_tuned(); generate_mil810h_disturbance(cfg.sim.stopTime, 200);
eval_mil810h_error(); fuzzyRes = eval_mil810h_fuzzy(); hybRes = eval_mil810h_hybrid();
sweepRes = eval_2axis_isolator_sweep(); axis2Res = eval_2axis_core();
modalRes = check_modal_safety(); actRes = check_actuator_limits();
drvRes = eval_sensor_and_driver(); pixRes = eval_pixel_jitter(hybRes.hybRmsMrad, hybRes.hybMaxMrad);
summary.pidRmsMrad = hybRes.pidRmsMrad; summary.fuzzyRmsMrad = fuzzyRes.fisRmsMrad; summary.hybRmsMrad = hybRes.hybRmsMrad;
summary.pitch1xRmsMrad = sweepRes(1).pitchRmsMrad; summary.roll1xRmsMrad = sweepRes(1).rollRmsMrad;
summary.pitchHybRmsMrad = axis2Res.pitchHybRmsMrad; summary.rollHybRmsMrad = axis2Res.rollHybRmsMrad;
summary.noisyRmsMrad = drvRes.noisyRmsMrad; summary.healthy = healthRes.allHealthy;
summary.targetMet = (axis2Res.pitchHybRmsMrad < 1.0) && (axis2Res.rollHybRmsMrad < 1.0);
export_tubitak_report(summary, modalRes, actRes, pixRes, axis2Res);
fprintf('\n================ 2 EKSENLI TESTLER TAMAMLANDI ================\n');
end

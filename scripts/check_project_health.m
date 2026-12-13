function healthRes = check_project_health()
% CHECK_PROJECT_HEALTH Kritik dosya ve FIS model butunlugunu dogrular.
rootDir = pwd;
requiredFiles = {
    fullfile(rootDir, 'src', 'config_gimbal.m'),
    fullfile(rootDir, 'src', 'build_gimbal_fis.m'),
    fullfile(rootDir, 'src', 'run_all_gimbal_tests.m'),
    fullfile(rootDir, 'scripts', 'eval_mil810h_hybrid.m'),
    fullfile(rootDir, 'scripts', 'eval_2axis_isolator_sweep.m'),
    fullfile(rootDir, 'scripts', 'check_modal_safety.m'),
    fullfile(rootDir, 'scripts', 'check_actuator_limits.m'),
    fullfile(rootDir, 'scripts', 'eval_pixel_jitter.m'),
    fullfile(rootDir, 'scripts', 'eval_sensor_and_driver.m'),
    fullfile(rootDir, 'scripts', 'export_tubitak_report.m'),
    fullfile(rootDir, 'models', 'gimbal_fis.fis'),
    fullfile(rootDir, 'cad_imports', 'parca_notlari.csv'),
    fullfile(rootDir, 'CLAUDE.md'),
    fullfile(rootDir, 'README.md')
};

missing = {};
for i = 1:numel(requiredFiles)
    if exist(requiredFiles{i}, 'file') ~= 2
        missing{end+1} = requiredFiles{i}; %#ok<AGROW>
    end
end

fisOk = false;
ruleCount = 0;
fisPath = fullfile(rootDir, 'models', 'gimbal_fis.fis');
if exist(fisPath, 'file') == 2
    try
        fisObj = readfis(fisPath);
        ruleCount = numel(fisObj.Rules);
        fisOk = (numel(fisObj.Inputs) == 2) && (numel(fisObj.Outputs) == 1) && (ruleCount > 0);
    catch
        fisOk = false;
    end
end

healthRes.missingCount = numel(missing);
healthRes.missingFiles = missing;
healthRes.fisOk = fisOk;
healthRes.ruleCount = ruleCount;
healthRes.allHealthy = (healthRes.missingCount == 0) && fisOk;

fprintf('\n=== PROJE SAGLIK KONTROLU ===\n');
fprintf('Eksik Kritik Dosya : %d\n', healthRes.missingCount);
fprintf('FIS Model Durumu    : %s (%d kural)\n', string(fisOk), ruleCount);
fprintf('Genel Saglik        : %s\n', string(healthRes.allHealthy));
end

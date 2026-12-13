function res = import_cad_simscape(cadFileName, loadMassKg)
% IMPORT_CAD_SIMSCAPE Ugur'dan gelen CAD dosyasini ve parca yukunu Simscape/dinamik analize hazirlar.
addpath(fullfile(pwd, 'src'));
addpath(fullfile(pwd, 'scripts'));
addpath(fullfile(pwd, 'models'));

if nargin < 2 || isempty(loadMassKg)
    loadMassKg = 0.30; % Varsayilan 300 g elektro-optik dummy yuk
end

cfg = config_gimbal();
cadDir = fullfile(pwd, 'cad_imports');
outDir = fullfile(pwd, 'results');
simDir = fullfile(pwd, 'models', 'simscape');

if nargin < 1 || isempty(cadFileName)
    files = [dir(fullfile(cadDir, '*.step')); dir(fullfile(cadDir, '*.stp')); ...
             dir(fullfile(cadDir, '*.stl')); dir(fullfile(cadDir, '*.x_t'))];
    if ~isempty(files)
        cadFileName = files(1).name;
    else
        cadFileName = '';
    end
end

cadFullPath = fullfile(cadDir, cadFileName);
hasCadFile = ~isempty(cadFileName) && (exist(cadFullPath, 'file') == 2);

% Yaklasik atalet hesabi (silindirik/kutu gimbal yuk yakla?imi)
r_eq = 0.045; % 45 mm esdeger yaricap
J_payload = 0.5 * loadMassKg * (r_eq^2);
J_total = cfg.motor.Jm + J_payload;

% Simscape Multibody model hazirligi (varsa smimport kullan, yoksa taslak model olustur)
modelName = 'gimbal_cad_simscape';
slxPath = fullfile(simDir, [modelName '.slx']);
importedFromCad = false;

if hasCadFile && exist('smimport', 'file') == 2
    try
        smimport(cadFullPath, 'ModelName', modelName);
        if exist([modelName '.slx'], 'file') == 2
            movefile([modelName '.slx'], slxPath, 'f');
            importedFromCad = true;
        end
    catch ME
        warning('smimport uyarisi: %s', ME.message);
    end
end

if ~importedFromCad
    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    new_system(modelName);
    open_system(modelName);
    add_block('simulink/Sources/Step', [modelName '/Tork_Komutu'], 'Position', [80 100 130 130]);
    add_block('simulink/Continuous/Transfer Fcn', [modelName '/Gimbal_Yuk_Dinamigi'], ...
        'Numerator', sprintf('[%g]', cfg.motor.Ktm), ...
        'Denominator', sprintf('[%g %g]', J_total, (cfg.motor.Ktm * cfg.motor.Ke / cfg.motor.Ra)), ...
        'Position', [220 90 360 140]);
    add_block('simulink/Sinks/Out1', [modelName '/Aci_Cikisi'], 'Position', [450 105 480 125]);
    add_line(modelName, 'Tork_Komutu/1', 'Gimbal_Yuk_Dinamigi/1');
    add_line(modelName, 'Gimbal_Yuk_Dinamigi/1', 'Aci_Cikisi/1');
    save_system(modelName, slxPath);
    close_system(modelName, 0);
end

% MIL-STD-810H bozucu altinda yeni ataletle hizli dogrulama
distPath = fullfile(outDir, 'mil810h_disturbance.mat');
if exist(distPath, 'file') ~= 2
    dist = generate_mil810h_disturbance(cfg.sim.stopTime, 200);
else
    loaded = load(distPath, 'dist');
    dist = loaded.dist;
end

s = tf('s');
G_elec = 1 / (cfg.motor.La * s + cfg.motor.Ra);
G_mech = 1 / (J_total * s);
G_gyro = (cfg.gyro.wn^2) / (s^2 + 2*cfg.gyro.zeta*cfg.gyro.wn*s + cfg.gyro.wn^2);
G_plant = cfg.motor.Ktm * G_mech * G_elec;
C_pid = cfg.ctrl.Kp + cfg.ctrl.Ki/s + cfg.ctrl.Kd*s;
y_err_mrad = lsim(feedback(G_plant, C_pid * G_gyro), dist.signal, dist.t) * 1000;

res.cadFile = cadFileName;
res.hasCadFile = hasCadFile;
res.importedFromCad = importedFromCad;
res.slxPath = slxPath;
res.loadMassKg = loadMassKg;
res.J_total = J_total;
res.pidRmsMrad = rms(y_err_mrad);
res.pidMaxMrad = max(abs(y_err_mrad));

fprintf('\n=== CAD / SIMSCAPE ANALIZ OZETI ===\n');
if hasCadFile
    fprintf('CAD Dosyasi        : %s (Simscape aktarim: %d)\n', cadFileName, importedFromCad);
else
    fprintf('CAD Dosyasi        : Henuz yok (cad_imports/ bos, varsayilan yuk kullanildi)\n');
end
fprintf('Simscape Modeli    : %s\n', slxPath);
fprintf('Yuk Kutlesi / J_top: %.3f kg | %.6f kg*m^2\n', loadMassKg, J_total);
fprintf('Guncel PID RMS/Max : %.4f mrad / %.2f mrad\n', res.pidRmsMrad, res.pidMaxMrad);
end

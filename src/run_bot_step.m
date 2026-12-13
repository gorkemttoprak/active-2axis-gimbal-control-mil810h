function status = run_bot_step(varargin)
% RUN_BOT_STEP Parametreleri gunceller, dogrular ve simulasyona hazirlar.
% Kullanim: run_bot_step('motor.Ra', 42, 'gyro.wn', 60)

cfg = config_gimbal();

for i = 1:2:numel(varargin)
    keyPath = varargin{i};
    newVal  = varargin{i+1};
    parts   = split(keyPath, '.');
    if numel(parts) == 2
        cfg.(parts{1}).(parts{2}) = newVal;
    else
        warning('Gecersiz parametre yolu: %s', keyPath);
    end
end

assignin('base', 'cfg', cfg);
assignin('base', 'Ra', cfg.motor.Ra);
assignin('base', 'La', cfg.motor.La);
assignin('base', 'Ktm', cfg.motor.Ktm);
assignin('base', 'Ke', cfg.motor.Ke);
assignin('base', 'Jm', cfg.motor.Jm);
assignin('base', 'wn', cfg.gyro.wn);
assignin('base', 'zeta', cfg.gyro.zeta);

status.updatedAt = datestr(now);
status.cfg       = cfg;
disp('Parametreler guncellendi ve base workspace aktarildi.');
end

function cfg = config_gimbal()
% CONFIG_GIMBAL Aktif Gimbal Stabilizasyon Botu Yapilandirma Dosyasi
% Gelistirme sirasinda degisen parametreleri buradan guncelleyin.

% 1. DC Servo Motor Parametreleri (Guncellenebilir)
cfg.motor.Ra  = 45;        % Armatur direnci [Ohm]
cfg.motor.La  = 0.003;     % Armatur enduktansi [H]
cfg.motor.Ktm = 0.85;      % Tork sabiti [Nm/A]
cfg.motor.Ke  = 0.85;      % Zit EMK sabiti [V/(rad/s)]
cfg.motor.Jm  = 0.0017;    % Rotor ataleti [kg*m^2]

% 2. Jiroskop Sensor Parametreleri (Guncellenebilir)
cfg.gyro.wn   = 50;        % Dogal frekans [rad/s]
cfg.gyro.zeta = 0.7;       % Sonum orani

% 3. Kontrolcu ve Simulasyon Hedefleri (Guncellenebilir)
cfg.ctrl.Kp          = 25.0;
cfg.ctrl.Ki          = 12.0;
cfg.ctrl.Kd          = 1.50;
cfg.ctrl.fisFile     = 'gimbal_fis.fis';
cfg.ctrl.mfLabels    = {'NL','NM','NS','ZR','PS','PM','PL'};
cfg.ctrl.ruleCount   = 49;
cfg.sim.modelName    = 'gimbal_simscape';
cfg.sim.stopTime     = 5.0;       % Simulasyon suresi [s]
cfg.sim.maxErrTarget = 0.001;     % Hedef acisal hata esigi [rad]
end

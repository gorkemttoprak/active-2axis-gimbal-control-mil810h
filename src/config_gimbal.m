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
cfg.gyro.wn = 140.0;        % Dogal frekans [rad/s]
cfg.gyro.zeta = 0.7;       % Sonum orani

% 3. Kontrolcu ve Simulasyon Hedefleri (Guncellenebilir)
cfg.ctrl.Kp = 38.00;
cfg.ctrl.Ki = 16.00;
cfg.ctrl.Kd = 2.40;
cfg.ctrl.fisFile     = 'gimbal_fis.fis';
cfg.ctrl.mfLabels    = {'NL','NM','NS','ZR','PS','PM','PL'};
cfg.ctrl.ruleCount   = 49;
cfg.sim.modelName    = 'gimbal_simscape';
cfg.sim.stopTime     = 5.0;       % Simulasyon suresi [s]
cfg.sim.maxErrTarget = 0.001;     % Hedef acisal hata esigi [rad]
end

%% Sensor Noise, Loop Latency & Derivative Filter (Real-World Robustness)
cfg.tau_delay    = 0.0015;   % [s] 1.5 ms MCU + SPI + PWM loop latency (e^-tau*s)
cfg.N_deriv      = 300.0;    % [rad/s] Derivative low-pass filter cutoff N/(1 + N/s)
cfg.imu_arw      = 0.15;     % [deg/sqrt(hr)] MEMS gyro Angle Random Walk noise density
cfg.imu_noise_sd = (cfg.imu_arw * pi / 180 / 60) * sqrt(1000); % [rad/s] RMS at 1 kHz

%% Actuator Saturation, Back-Calculation Anti-Windup & 2-Axis Cross-Coupling
cfg.V_max        = 24.0;     % [V] Bus supply voltage limit (+/- 24 V)
cfg.I_max        = 0.50;     % [A] Continuous armature current limit (tau_max = 0.425 Nm)
cfg.Kb_aw        = 12.5;     % [1/s] Back-calculation anti-windup tracking gain (1/Tt)
cfg.J_cross      = 1.4e-4;   % [kg*m^2] Pitch-Roll dynamic cross-coupling inertia
cfg.C_coriolis   = 8.5e-4;   % [N*m*s/rad] Coupled gimbal Coriolis/viscous cross-term
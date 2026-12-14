function cfg = config_gimbal()
% CONFIG_GIMBAL Central configuration for 2-Axis Active Gimbal Stabilization
% Payload: 300 g EO | Standard: MIL-STD-810H (15-45 Hz Chassis Band)

%% DC Servo Actuator Parameters
cfg.Ra  = 45.0;      % [Ohm] Armature resistance
cfg.La  = 0.003;     % [H] Armature inductance
cfg.Ktm = 0.85;      % [Nm/A] Torque constant
cfg.Ke  = 0.85;      % [V/(rad/s)] Back-EMF constant
cfg.Jm  = 1.7e-3;    % [kg*m^2] Rotor + gimbal axis inertia
cfg.Bm  = 1.2e-3;    % [N*m*s/rad] Viscous damping

%% Wire-Rope Passive Isolator & Structural Modes
cfg.f_iso    = 8.5;  % [Hz] Wire-rope isolator cutoff frequency
cfg.zeta_iso = 0.30; % [-] Isolator damping ratio
cfg.f_modes  = [7.47, 54.89, 101.79]; % [Hz] Modal decoupling frequencies

%% Baseline PID & 49-Rule Fuzzy-PID Gains (4-Kombine)
cfg.Kp0 = 38.00;
cfg.Ki0 = 16.00;
cfg.Kd0 = 2.40;

%% IMU Sensor Dynamics & Optical NFOV Parameters
cfg.wn_imu   = 140.0; % [rad/s] Gyro bandwidth
cfg.zeta_imu = 0.70;  % [-] Gyro damping ratio
cfg.fov_deg  = 3.0;   % [deg] Narrow Field of View (NFOV)
cfg.res_v    = 1080;  % [px] Vertical sensor resolution

%% Sim-to-Real Robustness (Delay, Noise, Saturation, Anti-Windup, Cross-Coupling)
cfg.tau_delay    = 0.0015; % [s] 1.5 ms loop latency (e^-tau*s)
cfg.N_deriv      = 300.0;  % [rad/s] Derivative low-pass filter N/(1 + N/s)
cfg.imu_arw      = 0.15;   % [deg/sqrt(hr)] MEMS gyro Angle Random Walk
cfg.V_max        = 24.0;   % [V] Bus supply voltage limit (+/- 24 V)
cfg.I_max        = 0.50;   % [A] Continuous current limit
cfg.Kb_aw        = 12.5;   % [1/s] Back-calculation anti-windup gain
cfg.C_coriolis   = 8.5e-4; % [N*m*s/rad] Pitch-Roll cross-coupling term
end
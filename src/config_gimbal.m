function c = config_gimbal()
% SI units unless otherwise specified. Values are model assumptions.
c.Ra = 45; c.La = 0.003; c.Ktm = 0.85; c.Ke = 0.85;
c.Jm = 1.7e-3; c.rollRatio = 1.15; c.Bm = 1.2e-3;
c.crossDamping = 8.5e-4;                 % symmetric viscous model, N m s/rad
c.f_iso = 8.5; c.zeta_iso = 0.30;        % Hz, damping ratio
c.wn_imu = 140; c.zeta_imu = 0.70;       % rad/s, damping ratio
c.imu_arw = 0.15;                        % deg/sqrt(hour), integrated angle noise
c.Kp0 = 38; c.Ki0 = 16; c.Kd0 = 2.4;
c.N_deriv = 300; c.Kb_aw = 12.5;        % 1/s
c.V_max = 24; c.I_max = 0.50;           % V saturation, A continuous rating
c.tau_delay = 0.0015;                    % s, command latency
c.dt = 0.001; c.duration = 5; c.settle = 0.50;
c.seeds = [42 73 101]; c.band = [15 45]; c.targetMrad = 1;
c.burstTimes = [1.50 3.25]; c.burstWidth = 0.045;
c.recoveryWindow = 0.100; c.recoveryFraction = 1.10;
c.fov_deg = 3; c.widthPx = 1920; c.radiusPx = 960;
c.fuzzyScale = 1;                        % 0 makes both schedulers revert to PID
c.inputSpan = [0.002 0.050];             % rad, rad/s
c.outputSpan = [26 8 1.8];               % max dKp, dKi, dKd
c.modalMass = [0.65 0.45 0.30];          % independent 3-DOF surrogate, kg
c.modalStiffness = [3600 48000 62000];   % N/m
end

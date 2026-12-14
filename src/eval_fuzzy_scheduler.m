function [dKp, dKi, dKd] = eval_fuzzy_scheduler(e_mrad, de_mrads)
% EVAL_FUZZY_SCHEDULER 49-Rule (7x7 FAM) Mamdani Gain-Scheduling Inference
% Inputs normalized to [-1, 1] over +/-2.0 mrad and +/-50.0 mrad/s

e_n  = max(-1, min(1, e_mrad / 2.0));
de_n = max(-1, min(1, de_mrads / 50.0));

centers = linspace(-1, 1, 7); % NL, NM, NS, ZR, PS, PM, PL
sigma   = 0.34;

mu_e  = exp(-0.5 * ((e_n  - centers) / sigma).^2);
mu_de = exp(-0.5 * ((de_n - centers) / sigma).^2);

% 7x7 Rule Base Weights (dKp_scale, dKi_scale, dKd_scale)
W_kp = [
    1.00  0.90  0.75  0.60  0.30  0.10  0.00;
    0.90  0.75  0.55  0.40  0.15  0.00 -0.10;
    0.75  0.55  0.35  0.20  0.00 -0.15 -0.25;
    0.60  0.40  0.20  0.00  0.20  0.40  0.60;
   -0.25 -0.15  0.00  0.20  0.35  0.55  0.75;
   -0.10  0.00  0.15  0.40  0.55  0.75  0.90;
    0.00  0.10  0.30  0.60  0.75  0.90  1.00
];

W_kd = [
    0.20  0.35  0.55  0.75  0.85  0.95  1.00;
    0.15  0.30  0.50  0.65  0.80  0.90  0.95;
    0.10  0.25  0.40  0.55  0.70  0.80  0.85;
    0.00  0.15  0.30  0.00  0.30  0.15  0.00;
    0.85  0.80  0.70  0.55  0.40  0.25  0.10;
    0.95  0.90  0.80  0.65  0.50  0.30  0.15;
    1.00  0.95  0.85  0.75  0.55  0.35  0.20
];

W_ki = 1.0 - 0.85 * abs(W_kp); % Reduce integral action during large shock transients

F = mu_e' * mu_de; % 7x7 firing strength matrix
f_sum = sum(F(:)) + 1e-12;

dKp = 26.0 * sum(sum(F .* W_kp)) / f_sum;
dKd =  1.8 * sum(sum(F .* W_kd)) / f_sum;
dKi =  8.0 * sum(sum(F .* W_ki)) / f_sum;
end
function f = build_gimbal_fis(c)
% Portable rule data for both gain schedulers. No external .fis is loaded.
if nargin == 0, c = config_gimbal(); end
f.span = c.inputSpan; f.gain = c.fuzzyScale*c.outputSpan;
f.centers = (-3:3)/3;
% Gaussian zero-order Sugeno singleton tables from d547a15.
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
f.singleton = [W_kp(:) W_ki(:) W_kd(:)];
f.sigma = 0.34;
% Original README rule matrix. Row = error, column = derivative.
% Output indices 1..7 mean NL, NM, NS, ZR, PS, PM, PL.
RP = [
    7 7 6 6 5 4 4;
    7 7 6 5 5 4 3;
    6 6 6 5 4 3 3;
    6 6 5 4 3 2 2;
    5 5 4 3 3 2 2;
    5 4 3 2 2 2 1;
    4 4 2 2 2 1 1];
RI = [
    1 1 2 2 3 4 4;
    1 1 2 3 3 4 4;
    1 2 3 3 4 5 5;
    2 2 3 4 5 6 6;
    2 3 4 5 5 6 7;
    4 4 5 5 6 7 7;
    4 4 5 6 6 7 7];
RD = [
    5 3 1 1 1 2 5;
    5 3 1 2 2 3 4;
    4 3 2 2 3 3 4;
    4 3 3 3 3 3 4;
    4 4 4 4 4 4 4;
    7 3 5 5 5 5 7;
    7 6 6 6 5 5 7];

f.rules = [RP(:) RI(:) RD(:)];
f.grid = (-60:60)/60;
f.outMF = max(0,1-3*abs(f.centers(:)-f.grid));
end

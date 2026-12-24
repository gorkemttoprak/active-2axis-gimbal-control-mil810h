function s = make_stimulus(c, seed, scale)
% Synthetic angular input. Does not implement a qualification test profile.
if nargin < 2, seed = c.seeds(1); end
if nargin < 3, scale = 1; end
assert(c.dt > 0 && c.duration > c.settle && c.settle >= 0 && ...
       c.dt < 0.5/max([c.band 37]) && isfinite(scale) && scale >= 0);
n = round(c.duration/c.dt);
assert(abs(n*c.dt - c.duration) < 1e-9 && n >= 8);
t = (0:n-1)*c.dt;
p = 0.0045*sin(2*pi*24*t) + 0.0032*sin(2*pi*37*t) ...
    + 0.018*exp(-((t-c.burstTimes(1))/c.burstWidth).^2).*sin(2*pi*28*(t-c.burstTimes(1))) ...
    - 0.016*exp(-((t-c.burstTimes(2))/c.burstWidth).^2).*sin(2*pi*32*(t-c.burstTimes(2)));
% Shift roll by 7 ms to avoid identical axis waveforms, zero-pad the start.
shift = min(n,round(0.007/c.dt));
s.t = t; s.seed = seed; s.scale = scale;
s.base = scale*[p; 0.85*[zeros(1,shift) p(1:n-shift)]];
previous = rng;
restore = onCleanup(@() rng(previous));
rng(seed,'twister');
s.noise = (c.imu_arw*pi/(180*60))*sqrt(c.dt)*cumsum(randn(2,n),2);
end

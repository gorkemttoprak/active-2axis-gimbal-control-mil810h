function dist = generate_mil810h_disturbance(stopTime, fs)
% GENERATE_MIL810H_DISTURBANCE Zirhli arac titresim/sarsinti bozucu profili uretir.
if nargin < 1, stopTime = 5.0; end
if nargin < 2, fs = 200; end

t = (0:1/fs:stopTime)';
rng(42);

% Dusuk-orta frekansli arac govde titresimi + sarsinti bilesenleri
vib = 0.08 * sin(2*pi*8*t) + 0.04 * sin(2*pi*22*t) + 0.02 * randn(size(t));
shock = 0.15 * exp(-((t - 1.5)/0.04).^2) - 0.12 * exp(-((t - 3.2)/0.05).^2);

dist.t = t;
dist.signal = vib + shock;
save(fullfile(pwd, 'results', 'mil810h_disturbance.mat'), 'dist');
disp('MIL-STD-810H bozucu profili kaydedildi: results/mil810h_disturbance.mat');
end

function m = measure_gimbal(c,s,o)
% RMS, peak angle and spectrum use the same post-transient [settle,T) window.
keep = s.t >= c.settle;
assert(nnz(keep) >= 4 && all(c.band>0) && c.band(1)<c.band(2));
y = o.los(:,keep); u = s.base(:,keep);
m.rmsMrad = 1000*sqrt(mean(y.^2,2));
m.peakMrad = 1000*max(abs(y),[],2);
m.baseMrad = 1000*sqrt(mean(u.^2,2));
focal = c.widthPx/(2*tan(c.fov_deg*pi/360));
m.pixels = [focal*sqrt(mean(tan(y(1,:)).^2)); c.radiusPx*sqrt(mean(y(2,:).^2))];
% Electrical checks include startup. These are sample-time values only.
m.currentPeakA = max(abs(o.current),[],2);
m.currentRmsA = sqrt(mean(o.current.^2,2));
m.torquePeakNm = c.Ktm*m.currentPeakA;
m.copperW = c.Ra*m.currentRmsA.^2;
m.voltagePeakV = max(abs(o.voltage),[],2);
m.voltageClips = sum(abs(o.request)>c.V_max,2);
m.overRating = sum(abs(o.current)>c.I_max,2);
% Periodic Hann, single-sided density in rad^2/Hz. Integrate bins in band.
n = size(y,2); w = 0.5-0.5*cos(2*pi*(0:n-1)/n);
z = [u;y]; z = (z-mean(z,2)).*w;
H = abs(fft(z,[],2)).^2*c.dt/sum(w.^2);
H = H(:,1:floor(n/2)+1);
H(:,2:ceil(n/2)) = 2*H(:,2:ceil(n/2));
m.freq = (0:floor(n/2))/(n*c.dt); m.psd = H;
band = (m.freq>=c.band(1) & m.freq<=c.band(2));
assert(any(band),'FFT resolution too low for selected band');
power = sum(H(:,band),2)/(n*c.dt);
m.bandDb = nan(2,1);
valid = (power(1:2)>0 & power(3:4)>0);
r = find(valid);
m.bandDb(r) = 10*log10(power(r)./power(r+2));
m.overSeconds = m.overRating*c.dt;
% First full trailing RMS window after each burst center that returns to
% <= 110% of the 0.5 s baseline ending four burst widths before the event.
L = max(1,round(c.recoveryWindow/c.dt));
m.recoverySec = nan(2,numel(c.burstTimes));
for j = 1:numel(c.burstTimes)
    t0 = c.burstTimes(j); stop = t0-4*c.burstWidth;
    pre = s.t>=stop-0.5 & s.t<stop;
    if ~any(pre), continue; end
    limit = c.recoveryFraction^2*mean(o.los(:,pre).^2,2);
    stopAt = c.duration;
    if j<numel(c.burstTimes), stopAt = c.burstTimes(j+1)-4*c.burstWidth; end
    post = find(s.t>=t0 & s.t<stopAt);
    if numel(post)<L, continue; end
    for a=1:2
        avg = conv(o.los(a,post).^2,ones(1,L)/L,'valid');
        hit = find(avg<=limit(a),1);
        if ~isempty(hit)
            m.recoverySec(a,j) = s.t(post(hit+L-1))+c.dt-t0;
        end
    end
end
end

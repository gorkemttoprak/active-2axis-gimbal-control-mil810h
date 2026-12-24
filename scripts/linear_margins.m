function out = linear_margins(c)
% First crossings, continuous-time fixed PID, independent axes, pure delay.
w = logspace(-2,4,24001); s = 1i*w;
J = c.Jm*[1 c.rollRatio];
C = c.Kp0+c.Ki0./s+c.Kd0*c.N_deriv*s./(s+c.N_deriv);
H = c.wn_imu^2./(s.^2+2*c.zeta_imu*c.wn_imu*s+c.wn_imu^2);
out.freq = w/(2*pi);
for a=1:2
    G = c.Ktm./(s.*((c.La*s+c.Ra).*(J(a)*s+c.Bm)+c.Ktm*c.Ke));
    L = C.*G.*H.*exp(-c.tau_delay*s);
    db = 20*log10(abs(L)); deg = unwrap(angle(L))*180/pi;
    out.loopDb(a,:) = db; out.phaseDeg(a,:) = deg;
    out.sensitivityDb(a,:) = -20*log10(abs(1+L));
    out.pmDeg(a) = 180+cross_value(db,deg,0);
    out.gmDb(a) = -cross_value(deg,db,-180);
end
end

function v = cross_value(x,y,target)
j = find(x(1:end-1)>=target & x(2:end)<target,1);
if isempty(j), v=NaN; return; end
v = y(j)+(target-x(j))*(y(j+1)-y(j))/(x(j+1)-x(j));
end

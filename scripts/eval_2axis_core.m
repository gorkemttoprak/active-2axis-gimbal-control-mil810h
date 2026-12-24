function o = eval_2axis_core(c,s,kind,isolated)
% Closed-loop two-axis stepper. One time column per sample before advancing.
if nargin == 0, c = config_gimbal(); end
if nargin < 2, s = make_stimulus(c); end
if nargin < 3, kind = 'mamdani'; end
if nargin < 4, isolated = true; end
n = numel(s.t);
assert(isequal(size(s.base),[2 n]) && isequal(size(s.noise),[2 n]));
assert(n>=2 && max(abs(s.t-(0:n-1)*c.dt))<1e-9 && c.tau_delay < n*c.dt);
assert(c.V_max>0 && c.N_deriv>0 && c.I_max>0 && c.Kb_aw>=0);
p = discrete_plant(c,isolated);
f = build_gimbal_fis(c);
scheduled = ~strcmp(kind,'pid');
k0 = repmat([c.Kp0 c.Ki0 c.Kd0],2,1);
K = k0; h = c.dt; alpha = c.N_deriv*h/(1+c.N_deriv*h);
x = zeros(14,1); integ = zeros(2,1); last = integ; rate = integ;
X = zeros(14,n); y = zeros(2,n); raw = y; gains = zeros(2,3,n);
v = zeros(2,n+p.q+1);
for k = 1:n
    X(:,k) = x;
    y(:,k) = p.C*x + p.D*s.base(:,k);
    e = -(x([11 13])+s.noise(:,k));       % zero reference, sensor output
    rate = rate + alpha*((e-last)/h-rate);
    if scheduled
        K = k0 + eval_fuzzy_scheduler(f,e,rate,kind);
    end
    gains(:,:,k) = K;
    raw(:,k) = K(:,1).*e + integ + K(:,3).*rate;
    u = max(-c.V_max,min(c.V_max,raw(:,k)));
    v(:,k+p.q+1) = u;
    integ = integ + h*(K(:,2).*e + c.Kb_aw*(u-raw(:,k)));
    x = p.Ad*x + p.base*s.base(:,k) + p.older*v(:,k) + p.newer*v(:,k+1);
    last = e;
end
assert(all(isfinite([X(:);y(:);raw(:);gains(:);x(:)])), 'Nonfinite trajectory');
o.kind = kind; o.isolated = isolated; o.seed = s.seed; o.scale = s.scale;
o.state = X; o.los = y; o.voltage = v(:,p.q+2:end); o.request = raw;
o.gains = gains; o.current = X([3 6],:);
o.metrics = measure_gimbal(c,s,o);
end

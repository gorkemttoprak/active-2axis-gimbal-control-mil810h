function p = discrete_plant(c, isolated)
% x = [pitch(th,w,i), roll(th,w,i), two 2-state mounts, two 2-state sensors].
% Continuous inputs = [baseP,baseR,voltsP,voltsR]. Angles in radians.
assert(all([c.Jm c.rollRatio c.La c.Ra c.Ke c.Ktm c.Bm c.wn_imu ...
    c.zeta_imu c.f_iso c.zeta_iso c.dt] > 0));
assert(abs(c.crossDamping)<c.Bm && c.tau_delay>=0 && isfinite(c.tau_delay));
A = zeros(14); B = zeros(14,4); C = zeros(2,14); D = zeros(2);
J = c.Jm*[1 c.rollRatio]; wi = 2*pi*c.f_iso; ws = c.wn_imu;
for a = 1:2
    m = (a-1)*3+1; j = (a-1)*2+7; z = j+4;
    A(m,m+1) = 1;
    A(m+1,[m+1 m+2 7-(m+1)]) = [-c.Bm c.Ktm -c.crossDamping]/J(a);
    A(m+2,m+1:m+2) = [-c.Ke -c.Ra]/c.La;
    B(m+2,2+a) = 1/c.La;
    C(a,m) = 1;
    A(j:j+1,j:j+1) = [0 1; -wi^2 -2*c.zeta_iso*wi];
    if isolated
        B(j+1,a) = wi^2;
        C(a,j:j+1) = [1 2*c.zeta_iso/wi];
    else
        D(a,a) = 1;
    end
    A(z,z+1) = 1;
    A(z+1,:) = ws^2*C(a,:);
    A(z+1,z:z+1) = [-ws^2 -2*c.zeta_imu*ws];
    B(z+1,1:2) = ws^2*D(a,:);
end
% Delay = q samples plus fraction r. Keep base fixed through both substeps.
% First r*dt uses command k-q-1. Remaining time uses command k-q.
q = floor(c.tau_delay/c.dt);
r = c.tau_delay/c.dt-q;
Z = [A B; zeros(4,18)];
if isfield(c,'testSteps')     % independent convergence check only
    E1 = rk4_steps(Z*(c.dt*r),c.testSteps);
    E2 = rk4_steps(Z*(c.dt*(1-r)),c.testSteps);
else
    E1 = expm(Z*(c.dt*r)); E2 = expm(Z*(c.dt*(1-r)));
end
E = E2*E1;
p.Ad = E(1:14,1:14); p.base = E(1:14,15:16);
p.older = E2(1:14,1:14)*E1(1:14,17:18);
p.newer = E2(1:14,17:18);
p.C = C; p.D = D; p.q = q; p.r = r; p.Z = Z;
end

function E = rk4_steps(Z,n)
% RK4 polynomial for an augmented LTI system with constant inputs.
D = Z/n;
E = (eye(size(Z))+D+D^2/2+D^3/6+D^4/24)^n;
end

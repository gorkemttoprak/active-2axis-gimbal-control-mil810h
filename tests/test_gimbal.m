function checks = test_gimbal()
% Regression and physics checks use the default fixture independent of sweeps.
c = config_gimbal();
p = discrete_plant(c,true);
assert(p.q==1 && abs(p.r-0.5)<1e-12 && any(p.older(:)) && any(p.newer(:)));
E = expm(p.Z*c.dt);
assert(norm([p.Ad p.base p.older+p.newer]-E(1:14,:),inf)<1e-8);
% Uncoupled steady state under 1 V. DC voltage law and torque balance.
d=c; d.crossDamping=0; d.tau_delay=0;
u = discrete_plant(d,false); x=zeros(14,1);
for k=1:3000
    x = u.Ad*x + u.newer(:,1);
end
omega = d.Ktm/(d.Ra*d.Bm+d.Ktm*d.Ke);
assert(abs(x(2)-omega)<1e-7 && abs(x(3)-omega*d.Bm/d.Ktm)<1e-8);
assert(all(x(4:6)==0) && ~any(u.older(:)));
% Roll response must be nonzero for pitch-only voltage with coupling.
assert(abs(p.newer(5,1))>1e-12 && p.newer(5,1)<0);
% Sensor and mechanical path have unity DC gain for constant base angle.
x = zeros(14,1);
for k=1:2000
    x=p.Ad*x+p.base(:,1);
end
assert(abs(p.C(1,:)*x-1)<1e-8 && abs(x(11)-1)<1e-8);
% Reproducibility, zero input, delayed impulse, and anti-windup.
d=c; d.duration=0.2; d.settle=0.01;
s = make_stimulus(d); assert(isequal(s,make_stimulus(d)));
z=s; z.base(:)=0; z.noise(:)=0;
a=eval_2axis_core(d,z,'mamdani',true);
assert(~any(a.los(:)) && ~any(a.current(:)));
z.noise(1,1)=1;
a=eval_2axis_core(d,z,'pid',false);
assert(a.current(1,2)==0 && abs(a.current(1,3))>0);
assert(max(abs(a.voltage(:)))<=d.V_max && a.metrics.voltageClips(1)>0);
noaw=d; noaw.Kb_aw=0;
b=eval_2axis_core(noaw,z,'pid',false);
assert(abs(a.request(1,2)-b.request(1,2))>1e-4);
% No path may multiply a completed PID trace by a fuzzy score.
a=eval_2axis_core(d,s,'pid',true); f=build_gimbal_fis(d);
assert(isequal(size(f.rules),[49 3]) && isequal(size(f.singleton),[49 3]));
center=eval_fuzzy_scheduler(f,0,0,'mamdani');
assert(norm(center-[0 0 -0.6])<1e-10);
for item={'sugeno','mamdani'}
    kind=item{1}; off=d; off.fuzzyScale=0;
    b=eval_2axis_core(off,s,kind,true);
    assert(isequal(a.state,b.state) && isequal(a.los,b.los));
    b=eval_2axis_core(d,s,kind,true);
    assert(any(a.voltage(:)~=b.voltage(:)) && any(a.state(:)~=b.state(:)));
    assert(max(abs(b.los(:)-reshape(p.C*b.state,[],1)))<1e-10);
    assert(all(b.metrics.peakMrad>=b.metrics.rmsMrad));
end
% Known 20 Hz, 1 mrad base, 0.5 mrad LOS. Power ratio = 4.
s = make_stimulus(c); s.base=repmat(1e-3*sin(2*pi*20*s.t),2,1);
q.los=s.base/2; q.current=0*s.base; q.voltage=q.current; q.request=q.current;
m=measure_gimbal(c,s,q);
assert(max(abs(m.bandDb-10*log10(4)))<1e-8);
assert(max(abs(m.rmsMrad-0.5/sqrt(2)))<1e-9);
assert(abs(m.pixels(2)-c.radiusPx*0.0005/sqrt(2))<1e-10);
assert(abs(sum(m.psd(1,:))/(nnz(s.t>=c.settle)*c.dt)-5e-7)<1e-13);
model=check_modal_safety(c);
assert(norm(model.hz-[7.9727;54.8904;101.7895],inf)<0.001);
tmp=[tempname '.csv']; fid=fopen(tmp,'wt'); assert(fid>=0);
clean=onCleanup(@() delete(tmp));
fprintf(fid,'parca_veya_mod,frekans_hz,max_gerilme_mpa,max_yer_degistirme_mm,notlar\n');
fprintf(fid,'Mod_1,0,0,0,pending\n'); fclose(fid);
res=import_fea_results(tmp,model.hz); assert(strcmp(res.status,'PENDING'));
fid=fopen(tmp,'wt');
fprintf(fid,'parca_veya_mod,frekans_hz,max_gerilme_mpa,max_yer_degistirme_mm,notlar\n');
fprintf(fid,'Mod_3,100,0,0,test\nMod_1,8,0,0,test\nMod_2,55,0,0,test\n');
fclose(fid); res=import_fea_results(tmp,model.hz);
assert(strcmp(res.status,'COMPARISON_ONLY') && isequal(res.hz,[8;55;100]));
% Fix controller sampling. Refine the plant independently on half-intervals.
s=make_stimulus(c); ref=eval_2axis_core(c,s,'pid',false);
checks.rk = zeros(3,4);
for j=1:3
    n=5*2^(j-1); test=c; test.testSteps=n;
    trial=eval_2axis_core(test,s,'pid',false);
    di = max(abs(trial.current(:)-ref.current(:)));
    dt = max(abs(trial.metrics.torquePeakNm-ref.metrics.torquePeakNm));
    dr = max(abs(trial.metrics.rmsMrad-ref.metrics.rmsMrad));
    checks.rk(j,:)=[c.dt*0.5/n di dt dr];
end
assert(all(diff(checks.rk(:,2))<0) && checks.rk(end,2)<1e-7 ...
    && checks.rk(end,3)<1e-7 && checks.rk(end,4)<1e-7);
checks.passed=true;
end

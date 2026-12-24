function report = Gimbal_Model_Karsilastir(matFile, saveFolder)
% GIMBAL_MODEL_KARSILASTIR    v1.1-rc1 için bağımsız model karşılaştırması
% MATLAB'da F5 veya Run. Önce run_gimbal() ile kayıt oluşturun.
% Üretilen raporlar ayrı bir klasöre yazılır. Proje kaynakları değişmez.
% Otomasyon için sonuc = Gimbal_Model_Karsilastir(matFile, saveFolder)
% Açısal girişler rad, model zaman birimi saniye. Donanım bağlantısı yok.
interactive=(nargin==0);
if interactive
    here=fileparts(mfilename('fullpath'));
    matFile=fullfile(here,'results','gimbal_run.mat');
    assert(exist(matFile,'file')==2,'Önce proje kökünde run_gimbal() çalıştırın.');
end
if nargin<2 || isempty(saveFolder), saveFolder=fullfile(fileparts(mfilename('fullpath')),'results'); end
matFile=char(matFile); saveFolder=char(saveFolder);
assert(exist(matFile,'file')==2 && isfolder(saveFolder),'Giriş dosyası veya çıktı klasörü bulunamadı.');
G=load(matFile,'summary','reference');
assert(isfield(G,'summary') && isfield(G,'reference') && ...
    strcmp(G.summary.version,'v1.1-rc1') && strcmp(G.summary.labels,'ABCDEF'), ...
    'Bu karşılaştırma v1.1-rc1 kaydı gerektirir.');
c=G.summary.cfg; s0=G.reference.stimulus;
assert(abs(c.dt-0.001)<1e-12 && abs(c.duration-5)<1e-9 && c.settle==0.5 ...
    && s0.seed==c.seeds(1) && s0.scale==1 && numel(s0.t)==5000 && ...
    max(abs(s0.t-(0:4999)*c.dt))<1e-9 && all(size(s0.base)==[2 5000]) ...
    && all(size(s0.noise)==[2 5000]),'Beklenmeyen örnekleme veya kayıt boyutu.');
if exist('OCTAVE_VERSION','builtin')
    engine=['GNU Octave ' version()];
else
    engine=['MATLAB ' version()];
end
fprintf('Kayıt = %s\n',matFile);
% Only seed 1 has complete time series. Regenerate other noise streams only
% with a matching engine family and verify each against both original RMSs.
sameEngine = strncmp(G.summary.engine,engine,6);
ids=c.seeds;
if ~sameEngine, ids=ids(1); end
report.engine=engine; report.sourceEngine=G.summary.engine;
report.seeds=ids; report.allSeeds=c.seeds; report.cfg=c;
report.labels={'Sabit bağlantı','Eski PID','Eski Mamdani','Serbest, açık devre', ...
               'Serbest, uçlar kısa devre','Yeni model, PID','Yeni model, Mamdani'};
report.rms=zeros(7,2,numel(ids)); report.peak=report.rms;
report.currentA=report.rms;
f=build_gimbal_fis(c);
legacy=make_model(c,'legacy'); open=make_model(c,'open'); drive=make_model(c,'drive');
verify_limits(c,legacy,drive,open);
for j=1:numel(ids)
    s=s0;
    if j>1, s.noise=make_noise(c,ids(j),numel(s.t)); s.seed=ids(j); end
    B=replay(c,s,legacy,'pid',f,0); D=replay(c,s,legacy,'mamdani',f,0);
    assert(max(abs(B.rms-G.summary.rms(2,:,j)))<1e-7 && ...
        max(abs(D.rms-G.summary.rms(4,:,j)))<1e-7,'Kayıt yeniden üretilemedi. Eski projenin sonuçları korunuyor.');
    if j==1
        assert(max(abs(B.y(:)-G.reference.runs{2}.los(:)))<1e-10 && ...
               max(abs(D.y(:)-G.reference.runs{4}.los(:)))<1e-10, ...
               'Zaman serisi uyuşmuyor. Lütfen özgün gimbal_run.mat dosyasını seçin.');
        report.oldPitchGoal=all(reshape(G.summary.rms(4,1,:)<c.targetMrad,[],1));
        report.oldRms=mean(G.summary.rms([2 4],:,:),3);
        locked=replay(c,s,legacy,'off',f,0);
        free=replay(c,s,open,'off',f,0);
        shorted=replay(c,s,drive,'off',f,0);
        assert(max(abs(locked.y(:)-B.mount(:)))<1e-11 && ...
               max(abs(locked.y(:)-shorted.mount(:)))<1e-11);
        assert(max(free.currentA)==0 && max(shorted.currentA)>0);
    end
    % Same profile, sensor data and control gains. Only the mechanics change.
    bp=replay(c,s,drive,'pid',f,0); dp=replay(c,s,drive,'mamdani',f,0);
    runs={locked,B,D,free,shorted,bp,dp};
    for k=1:numel(runs)
        report.rms(k,:,j)=runs{k}.rms;
        report.peak(k,:,j)=runs{k}.peak;
        report.currentA(k,:,j)=runs{k}.currentA;
    end
    if j==1
        report.linesHz=[24 37];
        keep=s.t>=c.settle; t=s.t(keep)';
        % Joint least-squares projection of the full record at 24 and 37 Hz.
        Q=[ones(size(t)),cos(2*pi*t*24),sin(2*pi*t*24),cos(2*pi*t*37),sin(2*pi*t*37)];
        for k=1:numel(runs)
            h=Q \ runs{k}.y(1,keep)';
            report.amp(k,:)=1000*[hypot(h(2),h(3)) hypot(h(4),h(5))];
        end
        report.phase=zeros(1,2);
        for k=1:2
            h=Q \ [locked.y(1,keep)' (runs{k+1}.y(1,keep)'-locked.y(1,keep)')];
            z=h(2,:)-1i*h(3,:);
            report.phase(k)=angle(z(2)/z(1))*180/pi;
        end
    end
    fprintf('Tohum %d doğrulandı. Aynı girişle karşılaştırma tamamlandı.\n',ids(j));
end
% Auxiliary test. Base stationary, noise off, initial pitch +1 mrad.
% There is no restoring spring or Coulomb friction in this idealization.
quiet=s0; quiet.noise(:)=0; quiet.base(:)=0;
modes={'off','off','pid','mamdani'}; systems={open,drive,drive,drive};
report.offset=zeros(4,2);
for j=1:4
    a=replay(c,quiet,systems{j},modes{j},f,1e-3);
    report.offset(j,:)=1000*sqrt(mean(a.y(:,quiet.t>=c.duration-0.5).^2,2))';
end
assert(all(abs(report.offset(1:2,1)-1)<1e-8),'Sıfır tork kontrolü başarısız.');
report.mean=mean(report.rms,3);
report.peakMean=mean(report.peak,3);
report.ampChange=100*(report.amp(2:3,:)./report.amp(1,:)-1);
fprintf('\nİzolatör açık, ortalama RMS hata (mrad)\n');
for k=1:7, fprintf('%-29s Pitch %8.5f   Roll %8.5f\n',report.labels{k},report.mean(k,:));end
fprintf('Özgün PID / Mamdani, 24 Hz genlik farkı = %+.2f%% / %+.2f%%\n',report.ampChange(:,1));
fprintf('İlk açısı 1 mrad olan ek deneyde son 0,5 s Pitch RMS (mrad)\n');
fprintf('Açık devre %.5f, kısa devre %.5f, PID %.5f, Mamdani %.5f\n',report.offset(:,1));
fprintf('Farklı mekanik varsayımların sonuçları doğrudan performans artışı sayılmaz.\n');
if ~sameEngine
    fprintf('Kayıt ve çalışma ortamı farklı. Yeni deneyler yalnızca saklanan ilk gürültü kaydını kullandı.\n');
end
[~,suffix]=fileparts(tempname(saveFolder));
dest=fullfile(saveFolder,['Gimbal_Karsilastirma_' suffix]);
assert(~isfolder(dest)); [ok,msg]=mkdir(dest); assert(ok,'%s',msg);
report.folder=dest;
write_results(report);
fprintf('Rapor = %s\n',fullfile(dest,'Ozet.html'));
if interactive && ~exist('OCTAVE_VERSION','builtin') && usejava('desktop')
    try
        web(fullfile(dest,'Ozet.html'),'-browser');
    catch
        fprintf('Raporu çıktı klasöründen açabilirsiniz.\n');
    end
end
if nargout==0, clear report; end
end

function a=make_noise(c,seed,n)
prev=rng; restore=onCleanup(@() rng(prev));
rng(seed,'twister');
a=(c.imu_arw*pi/(180*60))*sqrt(c.dt)*cumsum(randn(2,n),2);
end

function p=make_model(c,mode)
% Prescribed mount motion beta under the original linear isolator. No
% reaction of the gimbal on the mount. z = [betaFilter; betaFilterRate].
% beta = [1 2*zeta/wi]*z, so beta_dot follows from z_dot, no differencing.
% Drive/open: theta is the absolute payload angle. For a balanced direct
% drive with viscous bearings and no spring, omegaRel=theta_dot-beta_dot.
% J*theta_ddot=Kt*i-B*omegaRel, L*i_dot=u-R*i-Ke*omegaRel.
% Open: i=0. Shorted: u=0. Legacy: angle is relative, LOS=theta+beta,
% and the original model does not excite the motor states via beta_dot.
A=zeros(14); B=zeros(14,4); M=zeros(2,14); C=zeros(2,14);
ang=[1 4]; speed=[2 5]; cur=[3 6]; sensor=[11 13]; wi=2*pi*c.f_iso;
J=diag([c.Jm c.Jm*c.rollRatio]);
F=[c.Bm c.crossDamping;c.crossDamping c.Bm];
assert(all(eig(F)>=-1e-14) && all(diag(J)>0));
for a=1:2
    j=7+2*(a-1);
    A(j:j+1,j:j+1)=[0 1;-wi^2 -2*c.zeta_iso*wi];
    B(j+1,a)=wi^2; M(a,j:j+1)=[1 2*c.zeta_iso/wi];
end
V=zeros(2,14); V(:,speed)=eye(2); W=zeros(2,4);
C(:,ang)=eye(2);
if strcmp(mode,'legacy')
    C=C+M;
else
    V=V-M*A; W=-M*B;
end
A(ang,speed)=eye(2);
A(speed,:)=-(J\F)*V; B(speed,:)=-(J\F)*W;
if ~strcmp(mode,'open')
    A(speed,cur)=J\(c.Ktm*eye(2));
    A(cur,:)=(-c.Ke/c.La)*V;
    B(cur,:)=(-c.Ke/c.La)*W;
    A(cur,cur)=-(c.Ra/c.La)*eye(2); B(cur,3:4)=eye(2)/c.La;
end
A(sensor,sensor+1)=eye(2); A(sensor+1,:)=c.wn_imu^2*C;
A(sensor+1,sensor)=-c.wn_imu^2*eye(2);
A(sensor+1,sensor+1)=-2*c.zeta_imu*c.wn_imu*eye(2);
q=floor(c.tau_delay/c.dt); r=c.tau_delay/c.dt-q;
Z=[A B;zeros(4,18)]; u=expm(Z*(c.dt*r)); v=expm(Z*(c.dt*(1-r))); z=v*u;
p.A=z(1:14,1:14); p.B=z(1:14,15:16);
p.prev=v(1:14,1:14)*u(1:14,17:18); p.now=v(1:14,17:18);
p.q=q; p.C=C; p.M=M;
end

function z=replay(c,s,p,kind,f,initial)
n=numel(s.t); x=zeros(14,1); x([1 11])=initial;
on=~strcmp(kind,'off'); fuzzy=strcmp(kind,'mamdani');
K0=repmat([c.Kp0 c.Ki0 c.Kd0],2,1); K=K0;
h=c.dt; alpha=c.N_deriv*h/(1+c.N_deriv*h);
v=zeros(2,n+p.q+1); y=zeros(2,n); mount=y;
prev=[-initial;0]; integ=zeros(2,1); rate=integ; amps=y;
for k=1:n
    y(:,k)=p.C*x; mount(:,k)=p.M*x; amps(:,k)=x([3 6]);
    if on
        e=-(x([11 13])+s.noise(:,k));
        rate=rate+alpha*((e-prev)/h-rate);
        if fuzzy, K=K0+eval_fuzzy_scheduler(f,e,rate,kind);end
        raw=K(:,1).*e+integ+K(:,3).*rate;
        u=max(-c.V_max,min(c.V_max,raw));
        v(:,k+p.q+1)=u;
        integ=integ+h*(K(:,2).*e+c.Kb_aw*(u-raw)); prev=e;
    end
    x=p.A*x+p.B*s.base(:,k)+p.prev*v(:,k)+p.now*v(:,k+1);
end
assert(all(isfinite([y(:);amps(:);x(:);v(:)])),'Sayısal sonuç geçersiz.');
keep=s.t>=c.settle;
z.rms=1000*sqrt(mean(y(:,keep).^2,2))'; z.peak=1000*max(abs(y(:,keep)),[],2)';
z.currentA=max(abs(amps),[],2)'; z.y=y; z.mount=mount;
end

function verify_limits(c,legacy,drive,open)
% Identical voltage response for stationary base, electromagnetic torque in
% short circuit only, no transmission to a free load with zero damping.
x=zeros(14,1); y=x; a=x; b=x;
for k=1:100
    x=legacy.A*x+legacy.now(:,1)+legacy.prev(:,1);
    y=drive.A*y+drive.now(:,1)+drive.prev(:,1);
    a=open.A*a+open.B(:,1)*1e-3;
    b=drive.A*b+drive.B(:,1)*1e-3;
end
assert(norm(x-y,inf)<1e-8 && x(1)>0 && norm(a([3 6]))<1e-14 && norm(b([3 6]))>1e-12);
c.Bm=0;c.crossDamping=0; free=make_model(c,'open');
assert(norm(free.B(1:6,:),inf)<1e-12 && norm(free.A(1:6,7:10),inf)<1e-12);
end

function f = build_gimbal_fis(c)
% Portable rule data for Mamdani control. No external .fis is loaded.
f.span = c.inputSpan; f.gain = c.fuzzyScale*c.outputSpan;
f.centers = (-3:3)/3;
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

function delta = eval_fuzzy_scheduler(f, e, rate, kind)
% Input vectors in rad and rad/s. Result has one row per axis.
v = max(-1,min(1,[e(:) rate(:)]./f.span));
if strcmp(kind,'mamdani')
    % Triangular input/output membership, min implication, max aggregation.
    % Centroid of the sampled union, independently for each gain.
    a = max(0,1-3*abs(v(:,1)-f.centers));
    b = max(0,1-3*abs(v(:,2)-f.centers));
    delta = zeros(numel(e),3);
    for axis = 1:numel(e)
        w = min(a(axis,:)',b(axis,:));
        idx = find(w(:)>0);
        active = f.rules(idx,:);
        shapes = reshape(f.outMF(active(:),:),numel(idx),3,[]);
        unionMF = reshape(max(min(shapes,reshape(w(idx),[],1)),[],1),3,[]);
        delta(axis,:) = (unionMF*f.grid'./sum(unionMF,2))'.*f.gain;
    end
else
    error('Unknown gain scheduler: %s',kind);
end
end

function write_results(r)
% Keep machine-readable results and a self-contained, local HTML report.
id=fopen(fullfile(r.folder,'Karsilastirma.csv'),'wt','n','UTF-8');
assert(id>=0); closer=onCleanup(@() fclose(id));
fprintf(id,'test,seed,condition,axis,rms_mrad,peak_mrad,peak_current_A\n');
axes={'Pitch','Roll'};
for j=1:numel(r.seeds)
    for k=1:7
        for a=1:2
            fprintf(id,'titresim,%d,"%s",%s,%.10g,%.10g,%.10g\n',r.seeds(j), ...
              r.labels{k},axes{a},r.rms(k,a,j),r.peak(k,a,j),r.currentA(k,a,j));
        end
    end
end
for k=1:4
    for a=1:2
        fprintf(id,'ilk_aci_son_500_ms,,"%s",%s,%.10g,,\n',r.labels{k+3},axes{a},r.offset(k,a));
    end
end
assert(isempty(ferror(id))); clear closer
id=fopen(fullfile(r.folder,'Ozet.html'),'wt','n','UTF-8'); assert(id>=0);
closer=onCleanup(@() fclose(id));
put=@(s) fprintf(id,'%s\n',s);
put('<!doctype html><html lang="tr"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1">');
put('<title>Gimbal • Mekanik model karşılaştırması</title><style>');
put('body{margin:0;background:#eef3f6;color:#142e45;font:16px/1.5 system-ui,Arial,sans-serif}main{background:#fff;max-width:870px;margin:18px auto;padding:36px 5%;border-top:7px solid #027674}h1{font-size:32px;line-height:1.16;letter-spacing:-.7px;margin:10px 0 16px}h2{font-size:21px;line-height:1.25;margin:27px 0 8px}p{margin:7px 0}small,.note{display:block;color:#4a6276;font-size:14px}.cap{font-size:13px;font-weight:bold;letter-spacing:1.3px;color:#006e6b}.call{margin:16px 0;padding:15px 18px;background:#e6f5f1;border-left:4px solid #007870}header{border-bottom:1px solid #c7d6dd;padding-bottom:12px}');
put('.tab{overflow:auto;margin:12px 0}table{width:100%;font-size:15px;border-collapse:collapse;font-variant-numeric:tabular-nums;text-align:right}th,td{padding:8px 11px;border-bottom:1px solid #dfe8eb}th:first-child,td:first-child{text-align:left}th{color:#16354c;background:#deedf2;font-size:14px}tr:nth-child(even){background:#f1f6f8}th+th,td+td{white-space:nowrap}section{break-inside:avoid}ol{padding-left:20px}li{margin:5px 0}footer{margin-top:22px;padding-top:12px;border-top:1px solid #cbd7de;font-size:13px;color:#51697b}a{color:#036466}@media(max-width:600px){main{margin:0;padding:18px}h1{font-size:25px}th,td{padding:7px}}@media print{main{margin:0;padding:0;max-width:none}body{font-size:11pt;background:white}.tab{overflow:visible}th{color:#16354c}}');
put('</style></head><body><main><header><div class="cap">İKİ EKSENLİ GİMBAL &nbsp; / &nbsp; MODEL KARŞILAŞTIRMASI</div>');
put('<h1>Kamera, motor devre dışıyken nasıl hareket ediyor?</h1>');
put('<p>Özgün hesapta sıfır komut verildiğinde kamera, izolatörün üst plakasını aynen izliyor. Serbest bir eksenin davranışını incelemek için kamera açısı ile taban açısını ayrı modelledik.</p>');
put(sprintf('<small>Özgün kayıt &nbsp; %s &nbsp; • &nbsp; Karşılaştırma &nbsp; %s</small></header>',escape_html(r.sourceEngine),escape_html(r.engine)));
put('<div class="call"><b>İlk karar</b> &nbsp; Mekanik bağlantıyı ve sürücünün devre dışı durumunu belirleyene kadar kazançları koruyun. Farklı modeller arasındaki sayısal farklar, bir kontrolcünün başarısı olarak yorumlanamaz.</div>');
put('<section><h2>1 &nbsp; Özgün deneydeki sonuç</h2>');
put(sprintf('<p>Özgün kayıttaki tohumlar %s. İzolatör açıkken ortalama Pitch RMS hatası sabit PID için <b>%s mrad</b>, Mamdani için <b>%s mrad</b> oldu.</p>', ...
    mat2str(r.allSeeds),tr(r.oldRms(1,1),4),tr(r.oldRms(2,1),4)));
if ~r.oldPitchGoal
    put(sprintf('<p><b>Özgün hedef sağlanmadı.</b> Mamdani ile Pitch RMS hatasını tüm denemelerde %s mrad altında tutma hedefi karşılanmadı. Alternatif modelin sonuçları bu kararı değiştirmez.</p>',tr(r.cfg.targetMrad,1)));
end
put(sprintf('<p>Tohum %d için motor hareketi, 24 Hz bileşeninde plakanın hareketine göre PID için %s°, Mamdani için %s° faz farkı gösterdi. İki hareketin aynı yöndeki bileşenleri toplandı.</p>',r.seeds(1),tr(r.phase(1),1),tr(r.phase(2),1)));
put('<div class="tab"><table><thead><tr><th>Özgün hesap</th><th>24 Hz genlik</th><th>37 Hz genlik</th><th>24 Hz değişim</th></tr></thead><tbody>');
for k=1:3
    if k==1, change='Referans'; else, change=strrep(strrep(strrep(sprintf('%+.2f',r.ampChange(k-1,1)),'+','+%'),'-','-%'),'.',','); end
    put(sprintf('<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>',r.labels{k},tr(r.amp(k,1),4),tr(r.amp(k,2),4),change));
end
put('</tbody></table></div><small>Genlikler mrad cinsindendir. Aynı kayıtta iki sinüs ve bir sabit terim en küçük karelerle uyduruldu. Bu genlikler ile toplam RMS ayrı ölçütlerdir.</small></section>');
put('<section><h2>2 &nbsp; Aynı titreşim, farklı mekanik varsayımlar</h2>');
put(sprintf('<p>Yeniden hesaplanan tohumlar <b>%s</b>. İlk tohumda PID ve Mamdani açıları kayıtla eşleşti. Listelenen her tohum için özgün RMS değerleri de kontrol edildi.</p>',mat2str(r.seeds)));
if numel(r.seeds)<numel(r.allSeeds)
    put('<p class="note">MATLAB ve Octave farklı rastgele diziler üretebildiği için ek hesap yalnızca dosyadaki tam zaman kaydını kullanıyor.</p>');
end
put('<p class="note">İzolatör her satırda açık. İlk üç satır özgün model, son dört satır dengeli ve doğrudan tahrikli bir eksen varsayımı. Aşağıdaki tüm değerler mrad cinsindendir.</p>');
put('<div class="tab"><table><thead><tr><th>Bağlantı ve çalışma biçimi</th><th>Pitch RMS</th><th>Roll RMS</th><th>Pitch tepe</th><th>Roll tepe</th></tr></thead><tbody>');
for k=1:7
    if k==4, put('</tbody></table></div><div class="tab"><table><thead><tr><th>Alternatif mekanik model</th><th>Pitch RMS</th><th>Roll RMS</th><th>Pitch tepe</th><th>Roll tepe</th></tr></thead><tbody>');end
    put(sprintf('<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>',r.labels{k},tr(r.mean(k,1),5),tr(r.mean(k,2),5),tr(r.peakMean(k,1),5),tr(r.peakMean(k,2),5)));
end
put('</tbody></table></div><small>Ölçüm aralığı 0,5 s dahil, 5 s hariç. Birden çok tohumda, koşuların RMS ve mutlak tepe değerlerinin aritmetik ortalaması verilir. Serbest eksenler için açık devre sıfır akımı, kısa devre ise ideal sıfır uç gerilimini temsil eden matematiksel sınır durumlardır.</small></section>');
put('<section><h2>3 &nbsp; Kamera eğik başlarsa ne olur?</h2>');
put('<p>Ek deneyde kamera +1 mrad Pitch hatasıyla başladı. Taban hareketsiz, ölçüm gürültüsü kapalı. Aşağıda 5 saniyelik kaydın son 0,5 saniyesindeki RMS hata var.</p>');
put('<div class="tab"><table><thead><tr><th>Alternatif mekanik model</th><th>Pitch (mrad)</th><th>Roll (mrad)</th></tr></thead><tbody>');
for k=1:4
    put(sprintf('<tr><td>%s</td><td>%s</td><td>%s</td></tr>',r.labels{k+3},tr(r.offset(k,1),5),tr(r.offset(k,2),5)));
end
put('</tbody></table></div><p>Dengeli ve serbest bir eksen, başlangıç yönünü koruyarak az titreşebilir. Başlangıç açısını kendiliğinden sıfıra getiren bir yay bu modelde yok. Bu nedenle yönü düzeltme ve titreşimi azaltma görevlerini ayrı değerlendirmek gerekir.</p></section>');
put('<section><h2>4 &nbsp; Hangi bilgi gerekiyor?</h2><ol><li>CAD üzerinde yük doğrudan motor miline mi bağlı, yoksa kayış veya redüktör mü var? Ataletin referans eksenini de kaydedin.</li><li>Sürücü devre dışı kaldığında mil serbest mi kalıyor, elektriksel frenleme mi oluyor, yoksa mekanik bir kilit mi var? Sürücü belgesinde açıklanmıyorsa durumu belirsiz olarak bırakın.</li><li>Gerçek düzeneğe en uygun varsayımı seçtikten sonra PID ve Mamdani karşılaştırmasını aynı modelde yapın. Özgün 1 mrad ölçütünü koruyun.</li></ol>');
put('<p class="note">Alternatif modelde atalet mutlak eksen hızına, sönüm ve geri elektromotor kuvveti ise mil ile motor gövdesi arasındaki hız farkına bağlıdır. Yükün tabana geri etkisi, statik sürtünme, dişli boşluğu, kablo kuvveti ve eksen limitleri yoktur. Ölçümle doğrulama gerekir.</p></section>');
put('<footer>Yöntem kaynakları &nbsp; <a href="https://www.mathworks.com/help/simscape/ref/inertia.html">MathWorks · Atalet</a> &nbsp; / &nbsp; <a href="https://www.mathworks.com/help/simscape/ref/rotationaldamper.html">Dönel sönüm</a> &nbsp; / &nbsp; <a href="https://www.mathworks.com/help/simscape-electrical/ref/dcmotor.html">DC motor</a><br>Sentetik simülasyon • Donanım doğrulaması ve standart uygunluğu kapsam dışındadır.</footer></main></body></html>');
assert(isempty(ferror(id))); clear closer
end

function str=tr(value,places)
str=strrep(sprintf('%.*f',places,value),'.',',');
end

function s=escape_html(s)
s=strrep(strrep(strrep(char(s),'&','&amp;'),'<','&lt;'),'>','&gt;');
end

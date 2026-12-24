function out = Gimbal_Yon_Testi(matPath)
% GIMBAL_YON_TESTI - Salt okunur deney, v1.1-rc1, MATLAB R2025b.
% Once run_gimbal() ile kaydi olusturun. Sonra Run / F5 dugmesine basin.
% Kod ayarlari, proje dosyalarini ve mevcut raporu degistirmez.
% Alternatif kullanim: tablo = Gimbal_Yon_Testi('.../results/gimbal_run.mat')
if nargin<1
    matPath=fullfile(fileparts(mfilename('fullpath')),'results','gimbal_run.mat');
    if exist(matPath,'file')~=2
        error('Once proje kokunde run_gimbal() calistirin.');
    end
end
assert(exist(matPath,'file')==2,'Secilen MAT dosyasi bulunamadi.');
root=fileparts(fileparts(matPath));
src=fullfile(root,'src'); scripts=fullfile(root,'scripts');
assert(exist(fullfile(src,'make_stimulus.m'),'file')==2 && ...
       exist(fullfile(scripts,'eval_2axis_core.m'),'file')==2, ...
       'Projenin icindeki results/gimbal_run.mat dosyasini secin.');
oldPath=path; restore=onCleanup(@() path(oldPath));
addpath(src,scripts);
G=load(matPath,'reference','summary');
assert(strcmp(G.summary.version,'v1.1-rc1') && strcmp(G.summary.labels,'ABCDEF'), ...
    'Bu tani testi v1.1-rc1 icin hazirlandi.');
c=G.summary.cfg; n=numel(c.seeds);
assert(c.seeds(1)==G.reference.stimulus.seed && c.dt==0.001 && c.duration==5 && ...
       c.settle==0.5 && G.reference.stimulus.scale==1,'Beklenmeyen deney ayarlari.');
out.seeds=c.seeds;
out.methods={'Pasif','PID','Mamdani','Simetrik test'};
out.rms=zeros(n,4,2); out.peak=zeros(n,4,2);
out.signMismatch=zeros(n,2); out.rateClipPct=zeros(n,2);
fprintf('\nHer koşuda iki eksen için de izolatör açık. Açısal birim mrad.\n');
for j=1:n
    if j==1
        s=G.reference.stimulus; % Stored samples take precedence.
    else
        s=make_stimulus(c,c.seeds(j));
    end
    B=eval_2axis_core(c,s,'pid',true);
    D=eval_2axis_core(c,s,'mamdani',true);
    % Stop on mismatched RNG, model edits, or different files on the path.
    for i=[2 4]
        if i==2, x=B; else, x=D; end
        check=reshape(G.summary.rms(i,:,j),2,1);
        assert(max(abs(x.metrics.rmsMrad-check))<1e-7, ...
            'Kayit dogrulanamadi. MAT dosyasini olusturan MATLAB surumu ve kaynaklari kullanin.');
        if j==1
            ref=G.reference.runs{i};
            assert(max(abs(x.los(:)-ref.los(:)))<1e-9,'Kayitli sinyaller farkli.');
        end
    end
    c0=c; c0.Kp0=0; c0.Ki0=0; c0.Kd0=0;
    P=eval_2axis_core(c0,s,'pid',true);
    assert(all(P.voltage(:)==0),'Pasif kosulda gerilim sifir olmali.');
    rev=s; rev.base=-s.base; rev.noise=-s.noise;
    Bneg=eval_2axis_core(c,rev,'pid',true);
    Dneg=eval_2axis_core(c,rev,'mamdani',true);
    assert(max(abs(Bneg.los(:)+B.los(:)))<1e-9,'PID yon kontrolu basarisiz.');
    keep=s.t>=c.settle;
    out.signMismatch(j,:)=1000*sqrt(mean(((D.los(:,keep)+Dneg.los(:,keep))/2).^2,2))';
    [plain,rate]=test_loop(c,s,false);
    assert(max(abs(plain(:)-D.los(:)))<1e-9,'Tani kodu asil kayitla uyusmuyor.');
    out.rateClipPct(j,:)=100*mean(abs(rate(:,keep))>c.inputSpan(2),2)';
    sym=test_loop(c,s,true);
    traces={P.los,B.los,D.los,sym};
    for i=1:4
        y=1000*traces{i}(:,keep);
        out.rms(j,i,:)=reshape(sqrt(mean(y.^2,2)),1,1,2);
        out.peak(j,i,:)=reshape(max(abs(y),[],2),1,1,2);
    end
    fprintf('Tohum %d doğrulandı. Pitch RMS (pasif, PID, Mamdani, simetrik) = %.5f  %.5f  %.5f  %.5f\n', ...
        c.seeds(j),out.rms(j,:,1));
end
fprintf('\n%-17s %11s %11s %12s %12s\n','Ortalama','Pitch RMS','Roll RMS','Pitch tepe','Roll tepe');
for i=1:4
    fprintf('%-17s %11.5f %11.5f %12.5f %12.5f\n',out.methods{i}, ...
        mean(out.rms(:,i,1)),mean(out.rms(:,i,2)),mean(out.peak(:,i,1)),mean(out.peak(:,i,2)));
end
fprintf('Mamdani yön asimetrisi, ortalama RMS (Pitch / Roll) = %.5f / %.5f mrad\n',mean(out.signMismatch,1));
fprintf('Türev girişinde sınırı aşan örnekler (Pitch / Roll) = %.2f%% / %.2f%%\n',mean(out.rateClipPct,1));
fprintf('Simetrik koşul yalnızca teşhis içindir. Proje dosyaları değişmedi.\n');
if nargout==0, clear out; end
end

function [y,rates]=test_loop(c,s,paired)
% Diagnostic replay of the v1.1-rc1 isolated loop. Always validate unmodified
% replay against eval_2axis_core before using the sign-averaged variant.
p=discrete_plant(c,true); f=build_gimbal_fis(c);
n=numel(s.t); y=zeros(2,n); rates=y; v=zeros(2,n+p.q+1);
h=c.dt; alpha=c.N_deriv*h/(1+c.N_deriv*h);
K0=repmat([c.Kp0 c.Ki0 c.Kd0],2,1);
x=zeros(14,1); last=zeros(2,1); rate=last; integ=last;
for k=1:n
    y(:,k)=p.C*x+p.D*s.base(:,k);
    e=-(x([11 13])+s.noise(:,k));
    rate=rate+alpha*((e-last)/h-rate);
    rates(:,k)=rate;
    inc=eval_fuzzy_scheduler(f,e,rate,'mamdani');
    if paired
        inc=(inc+eval_fuzzy_scheduler(f,-e,-rate,'mamdani'))/2;
    end
    K=K0+inc;
    raw=K(:,1).*e+integ+K(:,3).*rate;
    u=max(-c.V_max,min(c.V_max,raw)); v(:,k+p.q+1)=u;
    integ=integ+h*(K(:,2).*e+c.Kb_aw*(u-raw));
    x=p.Ad*x+p.base*s.base(:,k)+p.older*v(:,k)+p.newer*v(:,k+1);
    last=e;
end
assert(all(isfinite(y(:))) && all(isfinite(rates(:))));
end

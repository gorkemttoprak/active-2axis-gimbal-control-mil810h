function fis = build_gimbal_fis(savePath)
% BUILD_GIMBAL_FIS 7 uyelik fonksiyonlu ve 49 kuralli Mamdani FIS uretir.
if nargin < 1
    savePath = fullfile(pwd, 'models', 'gimbal_fis.fis');
end

fis = mamfis('Name', 'gimbal_fis');

% Giris 1: Aci Hatasi (e) [-1, 1] rad
fis = addInput(fis, [-1 1], 'Name', 'e');
% Giris 2: Hata Turevi (de) [-5, 5] rad/s
fis = addInput(fis, [-5 5], 'Name', 'de');
% Cikis: Kontrol Sinyali (u) [-24, 24] V
fis = addOutput(fis, [-24 24], 'Name', 'u');

labels = {'NL','NM','NS','ZR','PS','PM','PL'};
eCenters  = linspace(-1, 1, 7);
deCenters = linspace(-5, 5, 7);
uCenters  = linspace(-24, 24, 7);

for i = 1:7
    wE  = (eCenters(2) - eCenters(1));
    wDe = (deCenters(2) - deCenters(1));
    wU  = (uCenters(2) - uCenters(1));
    fis = addMF(fis, 'e',  'trimf', [eCenters(i)-wE,   eCenters(i),  eCenters(i)+wE],   'Name', labels{i});
    fis = addMF(fis, 'de', 'trimf', [deCenters(i)-wDe, deCenters(i), deCenters(i)+wDe], 'Name', labels{i});
    fis = addMF(fis, 'u',  'trimf', [uCenters(i)-wU,   uCenters(i),  uCenters(i)+wU],   'Name', labels{i});
end

% 7x7 = 49 Kural Matrisi (MacVicar-Whelan standart tablosu)
ruleMat = [
    1 1 1 1 2 3 4;
    1 1 1 2 3 4 5;
    1 1 2 3 4 5 6;
    1 2 3 4 5 6 7;
    2 3 4 5 6 7 7;
    3 4 5 6 7 7 7;
    4 5 6 7 7 7 7
];

rules = zeros(49, 5);
idx = 1;
for r = 1:7
    for c = 1:7
        rules(idx, :) = [r, c, ruleMat(r, c), 1, 1];
        idx = idx + 1;
    end
end
fis = addRule(fis, rules);

writeFIS(fis, savePath);
disp(['FIS dosyasi olusturuldu: ' savePath]);
end

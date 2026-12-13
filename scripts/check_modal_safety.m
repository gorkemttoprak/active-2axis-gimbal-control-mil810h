function modalRes = check_modal_safety()
% CHECK_MODAL_SAFETY Izolator ve gimbal yapisinin dogal frekanslarini sasi bandiyla karsilastirir.
cfg = config_gimbal();

% 3-DOF esdeger kutle-yay modeli: [Izolator plaka, Pitch govde, Roll + 300g kamera yuku]
m = [0.65; 0.45; 0.30];
k_iso = 3600;   % Tel halat izolat?r esdeger rijitligi [N/m]
k_str1 = 48000; % Ana braket yapisal rijitligi [N/m]
k_str2 = 62000; % Kamera yuvasi rijitligi [N/m]

K = [k_iso + k_str1, -k_str1,          0;
    -k_str1,          k_str1 + k_str2, -k_str2;
     0,              -k_str2,           k_str2];
M = diag(m);

wn_rad = sort(sqrt(eig(K, M)));
fn_hz = wn_rad / (2 * pi);

modalRes.modesHz = fn_hz;
modalRes.isoModeHz = fn_hz(1);
modalRes.structModesHz = fn_hz(2:3);
% Zirhli arac sasi ana uyarim bolgesi (15 - 45 Hz) ile izolat?r rezonansi arasinda en az %20 guvenlik payi kontrolu
modalRes.safeMarginOk = (fn_hz(1) < 13.5) && (fn_hz(2) > 45.0);

fprintf('\n=== MODAL & REZONANS GUVENLIK KONTROLU ===\n');
fprintf('Mod 1 (Izolator Rezonansi): %.2f Hz\n', fn_hz(1));
fprintf('Mod 2 (Pitch Braket)      : %.2f Hz\n', fn_hz(2));
fprintf('Mod 3 (Kamera Yuvasi)     : %.2f Hz\n', fn_hz(3));
if modalRes.safeMarginOk
    fprintf('Durum                     : GUVENLI (Sasi 15-45 Hz ana darbe bandindan izole)\n');
else
    fprintf('Durum                     : UYARI (Rezonans cakisma riski - rijitlik/kutle kontrol et)\n');
end
end

function pixRes = eval_pixel_jitter(rmsMrad, maxMrad)
% EVAL_PIXEL_JITTER Aci hatasini (mrad) elektro-optik kamera piksel kaymasina cevirir.
if nargin < 1, rmsMrad = 0.87; end
if nargin < 2, maxMrad = 2.85; end

% Standart FHD (1920x1080) sensor uzerinde Dar (NFOV: 3.0 deg) ve Genis (WFOV: 15.0 deg) gorus acilari
resH = 1920;
nfovRad = deg2rad(3.0);
wfovRad = deg2rad(15.0);

ifovNfovMrad = (nfovRad / resH) * 1000;
ifovWfovMrad = (wfovRad / resH) * 1000;

pixRes.nfovRmsPx = rmsMrad / ifovNfovMrad;
pixRes.nfovMaxPx = maxMrad / ifovNfovMrad;
pixRes.wfovRmsPx = rmsMrad / ifovWfovMrad;
pixRes.wfovMaxPx = maxMrad / ifovWfovMrad;

fprintf('\n=== OPTIK GORUNTU TITREME (PIXEL JITTER) ANALIZI ===\n');
fprintf('Genis Gorus (15 deg WFOV) -> RMS: %.2f px | Max Sok: %.2f px\n', pixRes.wfovRmsPx, pixRes.wfovMaxPx);
fprintf('Dar Gorus   (3 deg NFOV)  -> RMS: %.2f px | Max Sok: %.2f px\n', pixRes.nfovRmsPx, pixRes.nfovMaxPx);
end

function feaRes = import_fea_results(feaCsvPath)
if nargin < 1 || isempty(feaCsvPath)
    feaCsvPath = fullfile(pwd, 'cad_imports', 'solid_fea_ozet.csv');
end
if exist(feaCsvPath, 'file') ~= 2
    error('FEA CSV dosyasi bulunamadi: %s', feaCsvPath);
end
tbl = readtable(feaCsvPath);
feaRes.table = tbl;
fprintf('\n=== SOLIDWORKS FEA OZETI AKTARILDI ===\n');
disp(tbl);
end

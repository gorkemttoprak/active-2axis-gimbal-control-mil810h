function out = import_fea_results(file, modelHz)
% Require identified modes 1..3. Ignore non-modal rows. No synthetic fill-in.
if nargin<1, file=fullfile(fileparts(fileparts(mfilename('fullpath'))),'cad_imports','solid_fea_ozet.csv'); end
if nargin<2, modelHz=nan(3,1); end
out.hz = nan(3,1); out.relativePct = nan(3,1); out.status = 'PENDING';
if ~exist(file,'file'), return; end
fid = fopen(file,'rt');
assert(fid>=0,'Cannot read FEA CSV');
cleanup = onCleanup(@() fclose(fid));
hdr = fgetl(fid);
if ~ischar(hdr) || isempty(regexp(hdr,'parca_veya_mod,frekans_hz,','once'))
    out.status = 'INVALID_HEADER'; return
end
seen = false(3,1);
while true
    row = fgetl(fid);
    if ~ischar(row), break; end
    fields = strsplit(row,',','CollapseDelimiters',false);
    id = regexpi(strtrim(fields{1}),'^mod[_ ]*([123])(?:$|[_ ])','tokens','once');
    if isempty(id), continue; end
    k = str2double(id{1});
    if seen(k) || numel(fields)<5
        out.status = 'INVALID_ROW'; return
    end
    seen(k) = true;
    val = str2double(fields{2});
    if ~isreal(val) || ~isfinite(val) || val<0
        out.status = 'INVALID_VALUE'; return
    end
    if val>0, out.hz(k) = val; end
end
if all(isfinite(out.hz))
    out.status = 'COMPARISON_ONLY';
    out.relativePct = 100*(modelHz(:)-out.hz)./out.hz;
end
end

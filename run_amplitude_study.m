function runs = run_amplitude_study()
% Replay the published MATLAB input. Scale only the base motion, never noise.
root = fileparts(mfilename('fullpath'));
oldpath = path; restore = onCleanup(@() path(oldpath));
addpath(fullfile(root,'scripts'),fullfile(root,'src'));
c = config_gimbal();
record = dlmread(fullfile(root,'data','replay42.csv'),',',1,0);
n = round(c.duration/c.dt);
assert(isequal(size(record),[n 5]) && all(isfinite(record(:))));
assert(max(abs(record(:,1)' - (0:n-1)*c.dt)) < 1e-12);
s.t = (0:n-1)*c.dt;
s.seed = 42;
s.noise = record(:,4:5)';
scales = [0.50 0.75 1 1.25 1.50];
kinds = {'pid','mamdani','sugeno'};
cases = 'BDF';
runs = cell(numel(scales),3);
for j = 1:numel(scales)
    s.scale = scales(j);
    s.base = scales(j)*record(:,2:3)';
    for k = 1:numel(kinds)
        o = eval_2axis_core(c,s,kinds{k},true);
        m = o.metrics;
        assert(all(isfinite([m.rmsMrad;m.peakMrad;m.torquePeakNm])));
        runs{j,k} = m;
        fprintf('%.2fx %s  RMS %.5f / %.5f mrad\n',s.scale,kinds{k},m.rmsMrad);
    end
end
out = fullfile(root,'results');
if ~exist(out,'dir'), mkdir(out); end
fid = fopen(fullfile(out,'amplitude_sweep.csv'),'wt'); assert(fid>=0);
done = onCleanup(@() fclose(fid));
fprintf(fid,['scale,case,controller,seed,pitch_rms_mrad,roll_rms_mrad,' ...
    'pitch_peak_mrad,roll_peak_mrad,pitch_peak_torque_Nm,roll_peak_torque_Nm\n']);
for j = 1:numel(scales)
    for k = 1:numel(kinds)
        m = runs{j,k};
        fprintf(fid,'%.2f,%c,%s,%d',scales(j),cases(k),kinds{k},s.seed);
        fprintf(fid,',%.10g',[m.rmsMrad;m.peakMrad;m.torquePeakNm]);
        fprintf(fid,'\n');
    end
end
assert(isempty(ferror(fid)));
end

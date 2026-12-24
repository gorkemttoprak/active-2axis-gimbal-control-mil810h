function summary = run_all_gimbal_tests()
root = fileparts(fileparts(mfilename('fullpath')));
previous = path; cleanup = onCleanup(@() path(previous));
addpath(fullfile(root,'src'),fullfile(root,'scripts'),fullfile(root,'tests'));
reportDir=fullfile(root,'results');
if ~exist(reportDir,'dir'), mkdir(reportDir); end
marker=fullfile(reportDir,'run_status.txt');
if exist(marker,'file'), delete(marker); end
fprintf('Running numerical regression tests...\n');
summary.checks=test_gimbal();
c = config_gimbal(); summary.cfg=c;
assert(~isfield(c,'testSteps'),'Remove the test-only integration override');
summary.modal=check_modal_safety(c);
summary.linear=linear_margins(c);
summary.version='v1.1-rc1';
if exist('OCTAVE_VERSION','builtin')
    summary.engine = ['GNU Octave ' version()];
else
    summary.engine = ['MATLAB ' version()];
end
summary.labels = 'ABCDEF';
kinds = {'pid','pid','mamdani','mamdani','sugeno','sugeno'};
summary.kinds=kinds;
ns = numel(c.seeds); assert(ns>0);
summary.rms = zeros(6,2,ns);
summary.trials = cell(6,ns);
for j = 1:ns
    stimulus=make_stimulus(c,c.seeds(j));
    fprintf('Paired runs A-F, seed %d\n',c.seeds(j));
    for i=1:6
        x=eval_2axis_core(c,stimulus,kinds{i},mod(i,2)==0);
        m=x.metrics;
        assert(all(isfinite([m.rmsMrad;m.peakMrad;m.torquePeakNm;m.bandDb;m.pixels])));
        assert(all(m.voltagePeakV<=c.V_max) && all(m.peakMrad>=m.rmsMrad));
        summary.rms(i,:,j)=m.rmsMrad';
        summary.trials{i,j}=m;
        if j==1
            reference.stimulus=stimulus; reference.runs{i}=x;
        end
    end
end
summary.mean=mean(summary.rms,3);
summary.spread=std(summary.rms,0,3);
summary.targetMet=all(reshape(summary.rms(4,:,:)<c.targetMrad,[],1));
export_tubitak_report(summary,reference,reportDir);
if c.fuzzyScale>0
    export_mamdani_fis(c,fullfile(reportDir,'scheduler_mamdani.fis'));
end
save(fullfile(reportDir,'gimbal_run.mat'),'summary','reference','-v7');
if summary.targetMet, goal='MET'; else, goal='NOT MET'; end
status=sprintf('Numerical tests passed. D target (< %.3g mrad, both axes, every seed): %s. FEA: %s.', ...
    c.targetMrad,goal,summary.modal.fea.status);
fid=fopen(marker,'wt'); assert(fid>=0);
fprintf(fid,'%s\n%s\n',summary.engine,status); assert(fclose(fid)==0);
fprintf('%s\nResults in %s\n',status,reportDir);
end

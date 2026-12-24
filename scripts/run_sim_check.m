function report = run_sim_check(file)
% Inspect an existing Simulink model explicitly, separate from numerical QA.
if nargin<1
    file=fullfile(fileparts(fileparts(mfilename('fullpath'))),'models','simscape','gimbal_cad_simscape.slx');
end
assert(exist(file,'file')==2,'Model file missing.');
assert(exist('load_system','file')~=0,'Simulink is required.');
[~,model]=fileparts(file);
assert(~bdIsLoaded(model),'Close the model before checking its on-disk copy.');
load_system(file); finish=onCleanup(@() close_system(model,0));
report.file=file;
report.types=find_system(model,'SearchDepth',1,'Type','Block');
report.types=cellfun(@(b) get_param(b,'BlockType'),report.types,'UniformOutput',false);
report.draft=numel(report.types)==3 && all(ismember({'Step','TransferFcn','Outport'},report.types));
if report.draft
    fprintf('Step / transfer function / output draft. CAD model not verified.\n');
else
    fprintf('Block inventory only. Check joints, frames, mass and inertia manually.\n');
end
end

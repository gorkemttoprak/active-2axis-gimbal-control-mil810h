function summary = run_gimbal()
% Run in the project root with MATLAB -batch "run_gimbal" or octave-cli.
root = fileparts(mfilename('fullpath'));
previous = path;
cleanup = onCleanup(@() path(previous));
addpath(fullfile(root,'src'),fullfile(root,'scripts'),fullfile(root,'tests'));
summary = run_all_gimbal_tests();
end

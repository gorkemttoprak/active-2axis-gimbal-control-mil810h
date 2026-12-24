function file = import_cad_simscape(xml)
% Optional manual import, outside the numerical tests. No placeholder fallback.
assert(nargin==1 && exist(xml,'file')==2, 'Provide an exported Multibody XML file');
[~,~,ext] = fileparts(xml);
assert(strcmpi(ext,'.xml'), 'Use a Simscape Multibody Link XML export with its geometry files.');
assert(exist('smimport','file')~=0, 'Simscape Multibody with smimport is required.');
folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'models','simscape');
[~,tag] = fileparts(tempname(folder));
name = ['import_' tag]; file = fullfile(folder,[name '.slx']);
assert(~exist(file,'file') && ~bdIsLoaded(name),'Choose a new model name.');
smimport(xml,'ModelName',name);
assert(bdIsLoaded(name),'Check the Simscape import diagnostics.');
save_system(name,file);
fprintf('Imported for manual inspection. Check axes, units, joints and inertia: %s\n',file);
end

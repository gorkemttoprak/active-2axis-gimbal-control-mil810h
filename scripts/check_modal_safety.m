function m = check_modal_safety(c)
% Independent lumped-mass reference, not a mechanical safety certificate.
if nargin == 0, c = config_gimbal(); end
k = c.modalStiffness;
assert(all(c.modalMass>0) && all(k>0));
K = [k(1)+k(2) -k(2) 0; -k(2) k(2)+k(3) -k(3); 0 -k(3) k(3)];
m.hz = sort(sqrt(eig(K,diag(c.modalMass))))/(2*pi);
m.inBand = m.hz>=c.band(1) & m.hz<=c.band(2);
root = fileparts(fileparts(mfilename('fullpath')));
m.fea = import_fea_results(fullfile(root,'cad_imports','solid_fea_ozet.csv'),m.hz);
end

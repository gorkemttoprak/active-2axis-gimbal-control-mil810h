function runs = eval_2axis_isolator_sweep(scales)
% Optional amplitude sensitivity study. Does not replace the main report.
if nargin==0, scales=[1 1.25 1.5]; end
c=config_gimbal(); runs=cell(numel(scales),3);
kinds={'pid','mamdani','sugeno'};
for j=1:numel(scales)
    s=make_stimulus(c,c.seeds(1),scales(j));
    for k=1:numel(kinds)
        o=eval_2axis_core(c,s,kinds{k},true);
        runs{j,k}=o.metrics;
        fprintf('%.2fx  %-8s  pitch %.5f  roll %.5f mrad\n',scales(j),kinds{k},o.metrics.rmsMrad);
    end
end
end

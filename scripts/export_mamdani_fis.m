function export_mamdani_fis(c,file)
% Write the same triangular Mamdani rules as the portable solver, in SI units.
f=build_gimbal_fis(c);
assert(all(f.span>0) && all(f.gain>0),'FIS ranges require positive spans.');
fid=fopen(file,'wt'); assert(fid>=0); finish=onCleanup(@() fclose(fid));
fprintf(fid,['[System]\nName=''scheduler_mamdani''\nType=''mamdani''\nVersion=2.0\n' ...
    'NumInputs=2\nNumOutputs=3\nNumRules=49\nAndMethod=''min''\nOrMethod=''max''\n' ...
    'ImpMethod=''min''\nAggMethod=''max''\nDefuzzMethod=''centroid''\n']);
labels={'NL','NM','NS','ZR','PS','PM','PL'};
sections={'Input1','Input2','Output1','Output2','Output3'};
names={'e_rad','de_rad_s','dKp','dKi','dKd'};
spans=[f.span f.gain];
for j=1:5
    value=spans(j);
    fprintf(fid,'\n[%s]\nName=''%s''\nRange=[%.16g %.16g]\nNumMFs=7\n',sections{j},names{j},-value,value);
    for k=1:7
        abc=(k-4+[-1 0 1])*value/3;
        fprintf(fid,'MF%d=''%s'':''trimf'',[%.16g %.16g %.16g]\n',k,labels{k},abc(1),abc(2),abc(3));
    end
end
fprintf(fid,'\n[Rules]\n');
for i=1:7
    for j=1:7
        r=f.rules(i+7*(j-1),:);
        fprintf(fid,'%d %d, %d %d %d (1) : 1\n',i,j,r(1),r(2),r(3));
    end
end
assert(isempty(ferror(fid)));
end

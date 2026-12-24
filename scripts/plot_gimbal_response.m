function plot_gimbal_response(s,ref,out)
% Headless, toolbox-free SVG export. Use full sample resolution in each view.
c=s.cfg; t=ref.stimulus.t; p=s.trials{1,1};
names={'Pitch','Roll'}; ids=[1 2 4]; labels={'A   PID','B   PID + ISO','D   Mamdani + ISO'};
stamp=sprintf('%s   /   seed %d   /   %s',s.version,c.seeds(1),s.engine);
for task=1:3
    switch task
        case 1
            title='Line of sight   /   first burst'; file='los.svg'; unit='mrad'; axisUnit='s';
            idx=t>=c.burstTimes(1)-0.15 & t<c.burstTimes(1)+0.30;
            if nnz(idx)<2, idx=true(size(t)); end
            x=t(idx); group=labels; data=zeros(3,numel(x),2);
            for i=1:3
                data(i,:,:) = reshape(1000*ref.runs{ids(i)}.los(:,idx)',1,[],2);
            end
        case 2
            title='LOS power density   /   Hann window'; file='psd.svg';
            unit='dB re 1 mrad^2/Hz'; axisUnit='Hz';
            idx=p.freq>=max(0,c.band(1)-5) & p.freq<=c.band(2)+5;
            x=p.freq(idx); group=labels; data=zeros(3,numel(x),2);
            for i=1:3
                vals=s.trials{ids(i),1}.psd(3:4,idx);
                data(i,:,:) = reshape(10*log10(max(1e-12,1e6*vals')) ,1,[],2);
            end
        case 3
            title='Sensitivity   /   continuous fixed PID'; file='sensitivity.svg';
            unit='dB'; axisUnit='Hz'; group={'Uncoupled model'};
            idx=find(s.linear.freq>0.1 & s.linear.freq<=50); idx=idx(1:6:end);
            x=s.linear.freq(idx); data=reshape(s.linear.sensitivityDb(:,idx)',1,[],2);
            stamp=[s.version '   /   linear model   /   ' s.engine];
    end
    fid=fopen(fullfile(out,file),'wt'); assert(fid>=0);
    finish=onCleanup(@() fclose(fid));
    fprintf(fid,'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 920 608" width="920" height="608">\n');
    fprintf(fid,'<title>%s</title><rect width="920" height="608" rx="14" fill="#f7fafc"/>\n',title);
    fprintf(fid,'<g font-family="Arial, sans-serif" fill="#18304d">\n');
    label(fid,28,36,title,23,'start'); label(fid,28,61,stamp,13,'start');
    colors={'#637589','#087b80','#c7511c'};
    for i=1:numel(group)
        px=390+(i-1)*165;
        fprintf(fid,'<rect x="%d" y="82" height="4" width="24" fill="%s"/>',px,colors{i});
        label(fid,px+30,89,group{i},13,'start');
    end
    for a=1:2
        top=130+(a-1)*250; low=top+174;
        z=data(:,:,a); minY=min(z(:)); maxY=max(z(:));
        range=max(maxY-minY,1e-8); minY=minY-range*0.07; maxY=maxY+range*0.07;
        label(fid,80,top-13,[names{a} '   /   ' unit],15,'start');
        for i=0:4
            y=low-i*174/4;
            fprintf(fid,'<path d="M80 %.2f h795" stroke="#d6e2eb"/>',y);
            label(fid,70,y+4,sprintf('%.2f',minY+i*(maxY-minY)/4),12,'end');
        end
        for i=0:5
            px=80+i*159;
            fprintf(fid,'<path d="M%.2f %d v174" stroke="#e0e9ef"/>',px,top);
            label(fid,px,low+20,sprintf('%.2f',x(1)+(x(end)-x(1))*i/5),12,'middle');
        end
        label(fid,910,low+20,axisUnit,12,'end');
        col=80+795*(x-x(1))/(x(end)-x(1));
        for i=1:size(z,1)
            row=low-174*(z(i,:)-minY)/(maxY-minY);
            fprintf(fid,'<polyline fill="none" stroke="%s" stroke-width="1.8" points="',colors{i});
            fprintf(fid,'%.2f,%.2f ',[col;row]); fprintf(fid,'"/>\n');
        end
    end
    fprintf(fid,'</g></svg>\n'); assert(isempty(ferror(fid)));
    clear finish
end
end

function label(fid,x,y,str,n,align)
str=strrep(strrep(strrep(str,'&','&amp;'),'<','&lt;'),'>','&gt;');
fprintf(fid,'<text x="%.2f" y="%.2f" font-size="%d" text-anchor="%s">%s</text>\n',x,y,n,align,str);
end

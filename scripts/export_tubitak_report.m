function export_tubitak_report(s,ref,out)
% All published numbers originate in the current run.
c=s.cfg; seed=c.seeds(1);
axisName={'Pitch','Roll'};
fid=fopen(fullfile(out,'metrics.csv'),'wt'); assert(fid>=0);
closeCSV=onCleanup(@() fclose(fid));
fprintf(fid,['case,controller,isolated,seed,axis,rms_mrad,peak_mrad,base_rms_mrad,' ...
    'attenuation_db,displacement_px,peak_torque_Nm,peak_A,rms_A,copper_W,' ...
    'peak_command_V,saturated_samples,over_rating_s,recovery1_s,recovery2_s\n']);
for j=1:numel(c.seeds)
    for i=1:6
        m=s.trials{i,j};
        for a=1:2
            fprintf(fid,'%c,%s,%d,%d,%s',s.labels(i),s.kinds{i},mod(i,2)==0,c.seeds(j),axisName{a});
            fprintf(fid,',%.10g',[m.rmsMrad(a) m.peakMrad(a) m.baseMrad(a) m.bandDb(a) ...
                m.pixels(a) m.torquePeakNm(a) m.currentPeakA(a) m.currentRmsA(a) ...
                m.copperW(a) m.voltagePeakV(a) m.voltageClips(a) m.overSeconds(a) ...
                m.recoverySec(a,:)]);
            fprintf(fid,'\n');
        end
    end
end
assert(isempty(ferror(fid)));
clear closeCSV
fid=fopen(fullfile(out,'teknik_rapor_ozeti.md'),'wt','n','UTF-8'); assert(fid>=0);
finish=onCleanup(@() fclose(fid));
fprintf(fid,'# İki eksenli gimbal deney raporu\n\n');
fprintf(fid,'**%s · %s**\n\n',s.version,s.engine);
fprintf(fid,'Sentetik açısal taban hareketi, sıfır referans, %.3g ms kontrol periyodu. ',1000*c.dt);
fprintf(fid,'Gürültü tohumları %s. Hata aralığı [%.3g, %.3g) s.\n\n',mat2str(c.seeds),c.settle,c.duration);
if s.targetMet, goal='sağlandı'; else, goal='sağlanmadı'; end
fprintf(fid,'Sayısal kontroller geçti. **D koşulunda her iki eksende, her tohumda %.3g mrad altı hedefi %s.**\n\n',c.targetMrad,goal);
fprintf(fid,'## Açısal hata\n\nTabloda koşu RMS değerlerinin ortalaması ve örnek standart sapması var. Birim mrad.\n\n');
fprintf(fid,'| Deney | Denetleyici | İzolatör | Pitch | Roll |\n|---|---|---|---:|---:|\n');
onoff={'Kapalı','Açık'};
for i=1:6
    fprintf(fid,'| %c | %s | %s | %.5f ± %.5f | %.5f ± %.5f |\n',s.labels(i), ...
        s.kinds{i},onoff{1+mod(i+1,2)},s.mean(i,1),s.spread(i,1),s.mean(i,2),s.spread(i,2));
end
fprintf(fid,'\n## Hangi değişiklik etkili oldu?\n\n');
fprintf(fid,'Her tohum için 100 × (1 − yeni RMS / önceki RMS) hesaplandı ve ortalaması alındı. Eksi değer hata artışıdır.\n\n');
fprintf(fid,'| Değişiklik | Pitch | Roll |\n|---|---:|---:|\n');
pairs = [1 2;1 3;2 4;1 5;2 6;1 4];
labels = {'A → B · İzolatör','A → C · Mamdani','B → D · İzolatörle Mamdani', ...
    'A → E · Sugeno','B → F · İzolatörle Sugeno','A → D · Birlikte'};
for i=1:size(pairs,1)
    pct=100*mean(1-s.rms(pairs(i,2),:,:)./s.rms(pairs(i,1),:,:),3);
    fprintf(fid,'| %s | %+.3f%% | %+.3f%% |\n',labels{i},pct(1),pct(2));
end
fprintf(fid,'\n## İlk gürültü kaydı · tohum %d\n\n',seed);
fprintf(fid,'Tepe tork ve akım başlangıçtan itibaren örnek anlarında hesaplandı. ');
fprintf(fid,'Pitch için %.3g° yatay görüş ve %d piksel genişlik, Roll için %g piksel yarıçap kullanıldı.\n\n',c.fov_deg,c.widthPx,c.radiusPx);
fprintf(fid,'| Deney | Eksen | Tepe mrad | RMS px | Tork N·m | Tepe A | %.3g A üstü s | %.3g–%.3g Hz bastırma dB | Toparlanma 1 / 2 s |\n',c.I_max,c.band(1),c.band(2));
fprintf(fid,'|---|---|---:|---:|---:|---:|---:|---:|---:|\n');
for i=1:6
    m=s.trials{i,1};
    for a=1:2
        fprintf(fid,'| %c | %s | %.4f | %.3f | %.5f | %.5f | %.4f | %.3f | %.3f / %.3f |\n', ...
            s.labels(i),axisName{a},m.peakMrad(a),m.pixels(a),m.torquePeakNm(a),m.currentPeakA(a), ...
            m.overSeconds(a),m.bandDb(a),m.recoverySec(a,1),m.recoverySec(a,2));
    end
end
fprintf(fid,'\nToparlanma, darbe merkezinden itibaren %.0f ms penceredeki RMS değerinin olay öncesi RMS değerinin %%%.0f seviyesine ilk dönüşüdür. ',1000*c.recoveryWindow,100*c.recoveryFraction);
fprintf(fid,'NaN gözlem aralığında dönüş bulunmadığını veya verinin yetersizliğini gösterir.\n\n');
fprintf(fid,'![İlk darbe](los.svg)\n\n![Açısal güç spektrumu](psd.svg)\n\n');
fprintf(fid,'## Sayısal yakınsama\n\nSabit PID, izolatör kapalı. Varsayılan testte denetleyici 1 ms aralıkla güncellendi. ');
fprintf(fid,'RK4 iç adımları, sabit girişli matris üsteli çözümüyle karşılaştırıldı.\n\n');
fprintf(fid,'| İç adım µs | En büyük akım farkı A | Tepe tork farkı N·m | RMS farkı mrad |\n|---:|---:|---:|---:|\n');
rk=s.checks.rk; rk(:,1)=rk(:,1)*1e6;
fprintf(fid,'| %.2f | %.3g | %.3g | %.3g |\n',rk');
fprintf(fid,'\n## Doğrusal referans ve mekanik model\n\n');
fprintf(fid,'Sabit PID ve ayrık eksen varsayımıyla sürekli zamanda ilk kesişimler hesaplandı. ');
fprintf(fid,'Bu değerler doğrusal olmayan iki eksenli sistem için kararlılık kanıtı sağlamaz.\n\n');
for a=1:2
    fprintf(fid,'- %s için faz marjı %.2f°, kazanç marjı %.2f dB.\n',axisName{a},s.linear.pmDeg(a),s.linear.gmDb(a));
end
fprintf(fid,'\n![Doğrusal duyarlılık](sensitivity.svg)\n\n');
fprintf(fid,'Üç kütleli eşdeğer modelin frekansları **%.3f, %.3f ve %.3f Hz**. ',s.modal.hz);
fprintf(fid,'FEA durumu **%s**. ',s.modal.fea.status);
if strcmp(s.modal.fea.status,'COMPARISON_ONLY')
    fprintf(fid,'Mod eşleşmesi elle kontrol edilmelidir. FEA değerlerine göre bağıl farklar %.3f%%, %.3f%%, %.3f%%.\n\n',s.modal.fea.relativePct);
else
    fprintf(fid,'Karşılaştırma için üç geçerli mod frekansı bekleniyor.\n\n');
end
fprintf(fid,'[Tüm koşuların CSV tablosu](metrics.csv) · [Varsayımlar ve sınırlar](../docs/muhendislik_ozeti.md)\n\n');
fprintf(fid,'Bu hesap akademik simülasyondur. Donanım testi veya MIL-STD-810H uygunluğu göstermez.\n');
assert(isempty(ferror(fid)));
clear finish
plot_gimbal_response(s,ref,out);
end

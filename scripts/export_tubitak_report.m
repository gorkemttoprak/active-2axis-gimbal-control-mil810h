function reportPath = export_tubitak_report(summary, modalRes, actRes, pixRes, axis2Res)
cfg = config_gimbal();
reportPath = fullfile(pwd, 'results', 'teknik_rapor_ozeti.md');
pImp = ((axis2Res.pitchPidRmsMrad - axis2Res.pitchHybRmsMrad)/max(axis2Res.pitchPidRmsMrad,1e-9))*100;
rImp = ((axis2Res.rollPidRmsMrad  - axis2Res.rollHybRmsMrad)/max(axis2Res.rollPidRmsMrad,1e-9))*100;
fid = fopen(reportPath, 'w', 'n', 'UTF-8');
fprintf(fid, '# 2 Eksenli (Pitch & Roll) Aktif Gimbal Stabilizasyonu - Teknik Analiz Ozeti\n\n');
fprintf(fid, '## 1. Sistem Parametreleri\n');
fprintf(fid, '- **Motor:** Ra = %.1f Ohm, La = %.4f H, Ktm = %.2f Nm/A, Ke = %.2f V/(rad/s), Jm = %.4f kg*m^2\n', cfg.motor.Ra, cfg.motor.La, cfg.motor.Ktm, cfg.motor.Ke, cfg.motor.Jm);
fprintf(fid, '- **Jiroskop:** wn = %.1f rad/s, zeta = %.2f\n', cfg.gyro.wn, cfg.gyro.zeta);
fprintf(fid, '- **Kontrolcu:** Kp = %.2f, Ki = %.2f, Kd = %.2f + 49 Kuralli Mamdani FIS\n\n', cfg.ctrl.Kp, cfg.ctrl.Ki, cfg.ctrl.Kd);
fprintf(fid, '## 2. 2 Eksenli (Pitch & Roll) Performans Karsilastirmasi\n');
fprintf(fid, '| Eksen & Kontrolcu | RMS Hata (mrad) | Max Hata (mrad) | Tepe Tork (Nm) | NFOV Jitter (px) |\n');
fprintf(fid, '| :--- | :---: | :---: | :---: | :---: |\n');
fprintf(fid, '| Pitch - Sabit PID | %.4f | - | - | - |\n', axis2Res.pitchPidRmsMrad);
fprintf(fid, '| **Pitch - Fuzzy-PID Hibrit (%%%.1f iyil.)** | **%.4f** | %.2f | %.4f | %.2f |\n', pImp, axis2Res.pitchHybRmsMrad, axis2Res.pitchHybMaxMrad, axis2Res.pitchPeakTauNm, axis2Res.pitchNfovPx);
fprintf(fid, '| Roll - Sabit PID | %.4f | - | - | - |\n', axis2Res.rollPidRmsMrad);
fprintf(fid, '| **Roll - Fuzzy-PID Hibrit (%%%.1f iyil.)** | **%.4f** | %.2f | %.4f | %.2f |\n\n', rImp, axis2Res.rollHybRmsMrad, axis2Res.rollHybMaxMrad, axis2Res.rollPeakTauNm, axis2Res.rollNfovPx);
fprintf(fid, '## 3. Yapisal Modal ve Genel Surucu Degerlendirmesi\n');
fprintf(fid, '- **Dogal Frekanslar:** Mod 1 (Izolator) = %.2f Hz, Mod 2 = %.2f Hz, Mod 3 = %.2f Hz\n', modalRes.modesHz(1), modalRes.modesHz(2), modalRes.modesHz(3));
fprintf(fid, '- **Genel Eyleyici & Gurultu:** Tepe Akim = %.4f A, Isil Kayip = %.4f W, Gurultu+Surucu RMS = %.4f mrad\n', actRes.peakCurrentA, actRes.rmsPowerW, summary.noisyRmsMrad);
fprintf(fid, '- **Genel Optik Jitter (1920x1080):** WFOV (15 deg) = %.2f px RMS | NFOV (3 deg) = %.2f px RMS\n', pixRes.wfovRmsPx, pixRes.nfovRmsPx);
fclose(fid);
end

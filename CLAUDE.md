# Tubitak_Gimbal_Bot - Proje Rehberi

Bu klasor zirhli arac ustu elektro-optik sistemler icin Bulanik Mantik tabanli aktif gimbal stabilizasyonu (Fuzzy-PID) calismalarini icerir.

## Temel Parametreler (src/config_gimbal.m)
- Motor: Ra = 45 Ohm, La = 0.003 H, Ktm = 0.85 Nm/A, Ke = 0.85 V/(rad/s), Jm = 0.0017 kg*m^2
- Jiroskop: wn = 50 rad/s, zeta = 0.7
- Kazanc ve Hedef: Kp = 25.0, Ki = 12.0, Kd = 1.50, hedef RMS hata < 1.0 mrad

## Calistirma Kurali
- MATLAB uzerinde tum testleri tek seferde kosmak icin: `run_all_gimbal_tests()`
- Cikti grafikleri `results/` klasorune yazilir ve inceleme icin sohbete yuklenir.

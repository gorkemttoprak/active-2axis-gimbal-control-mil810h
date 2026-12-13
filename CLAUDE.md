# Tubitak_Gimbal_Bot - Tam Kapsamli Proje ve Bot Rehberi

Bu proje, zirhli arac ustu elektro-optik sistemler (300g dummy yuk, Pitch & Roll eksenleri, pasif tel halat izolatör destekli) icin Bulanik Mantik (Fuzzy-PID) tabanli aktif gimbal stabilizasyonu simulasyon altyapisidir (TUBITAK 2209-A & MTU-1).

## 1. Tek Kaynak Parametre Haritasi
Tum ana parametreler `src/config_gimbal.m` icindedir:
- Motor: `Ra` (armatur direnci, Ohm), `La` (enduktans, H), `Ktm` (tork sabiti, Nm/A), `Ke` (geri EMK sabiti, V/(rad/s)), `Jm` (atalet momenti, kg*m^2)
- Jiroskop: `wn` (dogal frekans, rad/s), `zeta` (sonum orani)
- Kontrolcu ve Hedef: `Kp`, `Ki`, `Kd`, `fisFile` (`models/gimbal_fis.fis`, 7 uyelik fonksiyonu x 49 kural), `maxErrTarget` (RMS < 1.0 mrad)

## 2. Dogrudan Deger Degistirme Davranisi
Kullanici dosya adi belirtmeden deger degisikligi istediginde (ornegin "Ra'yi 55 yap", "Kp'yi 30 yap", "yuk kutlesini 0.45 kg yap"):
1. Once `src/config_gimbal.m` ile `src/` ve `scripts/` altindaki ilgili dosyalari oku.
2. Parametrenin tanimli oldugu satiri (ve varsa dogrudan sabit yazilmis satirlari) kendi karar vererek yerinde guncelle.
3. Degisen dosya adini, eski degeri ve yeni degeri net sekilde ozetle; kullaniciya MATLAB'da `run_all_gimbal_tests()` calistirmasini soyle.

## 3. SolidWorks, Teknik Resim & Simscape Kurali
- Gelen CAD dosyalarini (`*.step`, `*.stp`, `*.stl`, `*.x_t`) `cad_imports/` altinda ara; teknik resimdeki olcu/kutle/atalet notlarini `cad_imports/parca_notlari.csv` dosyasina yeni satir olarak ekle ve `scripts/import_cad_simscape.m` veya `src/config_gimbal.m` ile eslestir.
- Simscape ciktilari `models/simscape/gimbal_cad_simscape.slx` altina kaydedilir.

## 4. Kisa Komut Sozlugu (Intent Eslestirme)
- **"Solid / CAD / Simscape analiz et":** `cad_imports/`, `cad_imports/parca_notlari.csv` ve `scripts/import_cad_simscape.m` uzerinden kutle, atalet ve Simscape modelini guncelle.
- **"Modal / rezonans kontrol et":** `scripts/check_modal_safety.m` uzerinden izolatör ve govde dogal frekanslarini 15-45 Hz sasi bandina gore yorumla.
- **"Motor tork / akim / surucu sinirlarina bak":** `scripts/check_actuator_limits.m` ve `scripts/eval_sensor_and_driver.m` uzerinden tepe tork, akim, besleme gerilimi, olu bolge ve IMU gurultusunu degerlendir.
- **"Piksel kaymasi / jitter hesapla":** `scripts/eval_pixel_jitter.m` uzerinden WFOV/NFOV kamera gorus acisina gore piksel titremesini yorumla.
- **"Proje sagligini kontrol et":** `scripts/check_project_health.m` uzerinden eksik dosya ve FIS model butunlugunu kontrol et.
- **"Sok testi yap" / "Agir arazi dene":** `scripts/eval_2axis_isolator_sweep.m` icindeki `shockScales` dizisini guncelle.
- **"Rapor ozeti cikar":** `results/teknik_rapor_ozeti.md` dosyasini okuyup TUBITAK 2209-A / MTU-1 teknik rapor dilinde sun.


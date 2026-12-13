# 2 Eksenli (Pitch & Roll) Aktif Gimbal Stabilizasyonu

Zirhli arac ustu elektro-optik sistemler icin **MIL-STD-810H** titresim ve sok profilleri altinda calisan 2 eksenli (**Pitch & Roll**) aktif gimbal stabilizasyon projesi (TUBITAK 2209-A & MTU-1).

## Guncel Sistem ve Basarim Ozeti (`4-Kombine`)
- **Kontrolcu:** Sabit PID (`Kp = 38.00`, `Ki = 16.00`, `Kd = 2.40`) + 49 kuralli Mamdani Bulanik Mantik (Fuzzy-PID Hibrit)
- **Motor & Sensor:** DC servo motor (`Ra = 45 Ohm`, `La = 3 mH`, `Ktm = Ke = 0.85`, `Jm = 1.7e-3 kg*m^2`), IMU (`wn = 140.0 rad/s`, `zeta = 0.70`)
- **Izolasyon & Yuk:** Pasif tel halat izolatör (`~8.5 Hz`, `zeta = 0.30`), `300 g` elektro-optik dummy yuk
- **2 Eksenli RMS Hata (`< 1.0 mrad` hedef):**
  - **Pitch:** `0.3073 mrad` RMS (`%64.6` iyilesme, maks `1.14 mrad`, tepe tork `0.0168 Nm`, NFOV `11.27 px`)
  - **Roll:** `0.2609 mrad` RMS (`%64.5` iyilesme, maks `0.97 mrad`, tepe tork `0.0163 Nm`, NFOV `9.57 px`)

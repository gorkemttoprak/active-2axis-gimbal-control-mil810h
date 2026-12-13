# 2 Eksenli (Pitch & Roll) Aktif Gimbal Stabilizasyonu - Teknik Analiz Ozeti

## 1. Sistem Parametreleri
- **Motor:** Ra = 45.0 Ohm, La = 0.0030 H, Ktm = 0.85 Nm/A, Ke = 0.85 V/(rad/s), Jm = 0.0017 kg*m^2
- **Jiroskop:** wn = 140.0 rad/s, zeta = 0.70
- **Kontrolcu:** Kp = 38.00, Ki = 16.00, Kd = 2.40 + 49 Kuralli Mamdani FIS

## 2. 2 Eksenli (Pitch & Roll) Performans Karsilastirmasi
| Eksen & Kontrolcu | RMS Hata (mrad) | Max Hata (mrad) | Tepe Tork (Nm) | NFOV Jitter (px) |
| :--- | :---: | :---: | :---: | :---: |
| Pitch - Sabit PID | 0.8682 | - | - | - |
| **Pitch - Fuzzy-PID Hibrit (%64.6 iyil.)** | **0.3073** | 1.14 | 0.0168 | 11.27 |
| Roll - Sabit PID | 0.7358 | - | - | - |
| **Roll - Fuzzy-PID Hibrit (%64.5 iyil.)** | **0.2609** | 0.97 | 0.0163 | 9.57 |

## 3. Yapisal Modal ve Genel Surucu Degerlendirmesi
- **Dogal Frekanslar:** Mod 1 (Izolator) = 7.97 Hz, Mod 2 = 54.89 Hz, Mod 3 = 101.79 Hz
- **Genel Eyleyici & Gurultu:** Tepe Akim = 0.0992 A, Isil Kayip = 0.0643 W, Gurultu+Surucu RMS = 0.5030 mrad
- **Genel Optik Jitter (1920x1080):** WFOV (15 deg) = 1.83 px RMS | NFOV (3 deg) = 9.13 px RMS

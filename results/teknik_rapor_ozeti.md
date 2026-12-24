# İki eksenli gimbal deney raporu

**v1.1-rc1 · MATLAB 25.2.0.2998904 (R2025b)**

Sentetik açısal taban hareketi, sıfır referans, 1 ms kontrol periyodu. Gürültü tohumları [42 73 101]. Hata aralığı [0.5, 5) s.

Sayısal kontroller geçti. **D koşulunda her iki eksende, her tohumda 1 mrad altı hedefi sağlanmadı.**

## Açısal hata

Tabloda koşu RMS değerlerinin ortalaması ve örnek standart sapması var. Birim mrad.

| Deney | Denetleyici | İzolatör | Pitch | Roll |
|---|---|---|---:|---:|
| A | pid | Kapalı | 4.52699 ± 0.00031 | 3.82746 ± 0.00038 |
| B | pid | Açık | 1.10059 ± 0.00258 | 0.92871 ± 0.00143 |
| C | mamdani | Kapalı | 4.59404 ± 0.00848 | 3.86863 ± 0.00353 |
| D | mamdani | Açık | 1.10449 ± 0.00579 | 0.92981 ± 0.00100 |
| E | sugeno | Kapalı | 4.58693 ± 0.00033 | 3.86866 ± 0.00039 |
| F | sugeno | Açık | 1.11619 ± 0.00258 | 0.93972 ± 0.00140 |

## Hangi değişiklik etkili oldu?

Her tohum için 100 × (1 − yeni RMS / önceki RMS) hesaplandı ve ortalaması alındı. Eksi değer hata artışıdır.

| Değişiklik | Pitch | Roll |
|---|---:|---:|
| A → B · İzolatör | +75.688% | +75.736% |
| A → C · Mamdani | -1.481% | -1.076% |
| B → D · İzolatörle Mamdani | -0.355% | -0.119% |
| A → E · Sugeno | -1.324% | -1.076% |
| B → F · İzolatörle Sugeno | -1.418% | -1.185% |
| A → D · Birlikte | +75.602% | +75.707% |

## İlk gürültü kaydı · tohum 42

Tepe tork ve akım başlangıçtan itibaren örnek anlarında hesaplandı. Pitch için 3° yatay görüş ve 1920 piksel genişlik, Roll için 960 piksel yarıçap kullanıldı.

| Deney | Eksen | Tepe mrad | RMS px | Tork N·m | Tepe A | 0.5 A üstü s | 15–45 Hz bastırma dB | Toparlanma 1 / 2 s |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| A | Pitch | 19.8696 | 165.981 | 0.08041 | 0.09461 | 0.0000 | -0.212 | 0.148 / 0.159 |
| A | Roll | 16.8163 | 3.674 | 0.06783 | 0.07980 | 0.0000 | -0.181 | 0.156 / 0.167 |
| B | Pitch | 5.3134 | 40.458 | 0.02118 | 0.02492 | 0.0000 | 12.290 | 0.145 / 0.162 |
| B | Roll | 4.5208 | 0.891 | 0.01791 | 0.02107 | 0.0000 | 12.342 | 0.152 / 0.168 |
| C | Pitch | 21.4969 | 168.775 | 0.12277 | 0.14444 | 0.0000 | -0.226 | 0.150 / 0.159 |
| C | Roll | 18.0242 | 3.716 | 0.10329 | 0.12152 | 0.0000 | -0.184 | 0.157 / 0.166 |
| D | Pitch | 5.1653 | 40.737 | 0.03369 | 0.03964 | 0.0000 | 12.295 | 0.145 / 0.162 |
| D | Roll | 4.3960 | 0.894 | 0.02809 | 0.03304 | 0.0000 | 12.346 | 0.153 / 0.169 |
| E | Pitch | 20.4183 | 168.179 | 0.10162 | 0.11955 | 0.0000 | -0.312 | 0.148 / 0.159 |
| E | Roll | 17.2174 | 3.714 | 0.08536 | 0.10043 | 0.0000 | -0.262 | 0.156 / 0.166 |
| F | Pitch | 5.4274 | 41.029 | 0.02636 | 0.03102 | 0.0000 | 12.177 | 0.145 / 0.162 |
| F | Roll | 4.5990 | 0.902 | 0.02212 | 0.02602 | 0.0000 | 12.247 | 0.152 / 0.167 |

Toparlanma, darbe merkezinden itibaren 100 ms penceredeki RMS değerinin olay öncesi RMS değerinin %110 seviyesine ilk dönüşüdür. NaN gözlem aralığında dönüş bulunmadığını veya verinin yetersizliğini gösterir.

![İlk darbe](los.svg)

![Açısal güç spektrumu](psd.svg)

## Sayısal yakınsama

Sabit PID, izolatör kapalı. Varsayılan testte denetleyici 1 ms aralıkla güncellendi. RK4 iç adımları, sabit girişli matris üsteli çözümüyle karşılaştırıldı.

| İç adım µs | En büyük akım farkı A | Tepe tork farkı N·m | RMS farkı mrad |
|---:|---:|---:|---:|
| 100.00 | 1.47e-05 | 8.52e-07 | 6.93e-09 |
| 50.00 | 3.15e-07 | 1.83e-08 | 1.55e-10 |
| 25.00 | 1.41e-08 | 8.2e-10 | 7.17e-12 |

## Doğrusal referans ve mekanik model

Sabit PID ve ayrık eksen varsayımıyla sürekli zamanda ilk kesişimler hesaplandı. Bu değerler doğrusal olmayan iki eksenli sistem için kararlılık kanıtı sağlamaz.

- Pitch için faz marjı 56.36°, kazanç marjı 11.80 dB.
- Roll için faz marjı 55.87°, kazanç marjı 12.89 dB.

![Doğrusal duyarlılık](sensitivity.svg)

Üç kütleli eşdeğer modelin frekansları **7.973, 54.890 ve 101.789 Hz**. FEA durumu **PENDING**. Karşılaştırma için üç geçerli mod frekansı bekleniyor.

[Tüm koşuların CSV tablosu](metrics.csv) · [Varsayımlar ve sınırlar](../docs/muhendislik_ozeti.md)

Bu hesap akademik simülasyondur. Donanım testi veya MIL-STD-810H uygunluğu göstermez.

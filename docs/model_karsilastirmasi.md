# Mekanik varsayımlar ve yön testi

Bu sayfadaki sayılar MATLAB R2025b üzerinde yapılan araştırma denemelerinin üç tohumluk özetinden aktarılmıştır. Tohumlar 42, 73 ve 101. İzolatör her koşulda açık. RMS hesabı 0,5 s dahil, 5 s hariç aralığı kullanır. Tek bir sentetik taban hareketinin üç ayrı ölçüm gürültüsü kaydı kullanıldı.

## Özgün deney

[Özgün ölçüt tablosunda](../results/metrics.csv) denetleyici, eksen ve gürültü kaydı bazında 36 satır bulunur. Sabit PID ile izolatör eklemenin etkisi A ve B arasında, izolatör varken bulanık kazanç uyarlamasının etkisi ise B ile D veya B ile F arasında ölçülür.

Özgün hesapta sıfır motor komutu ve sıfır başlangıç durumuyla bağıl açı değişmez. Kamera açısı izolatörden geçen taban açısını izler. Bu, sabit bağlantıya eşdeğer bir referanstır. Serbest milin hareketine ilişkin çıkarımlar için alternatif model gerekir.

## Yön testi

| Özgün modeldeki seçenek | Pitch RMS (mrad) | Roll RMS (mrad) | Pitch tepe (mrad) | Roll tepe (mrad) |
|---|---:|---:|---:|---:|
| Sabit bağlantı | 1,04820 | 0,89059 | 5,01115 | 4,25948 |
| Sabit PID | 1,10059 | 0,92871 | 5,33374 | 4,51187 |
| Mamdani PID | 1,10449 | 0,92981 | 5,18434 | 4,38835 |
| İki yöndeki kazançların ortalaması | 1,10119 | 0,92890 | 5,42107 | 4,53316 |

Tepe sütunları koşu başına en büyük mutlak hatanın üç tohumdaki ortalamasıdır. Yön simetrisi deneyi, Mamdani için Pitch RMS değerini biraz düşürdü ve tepe hatasını artırdı. Bu seçenek yalnızca inceleme amacıyla tutuldu.

## Alternatif mekanik model

Dengeli bir yük ve doğrudan tahrik varsayıldı. Atalet denkleminde mutlak kamera hızı, sönüm ve geri elektromotor kuvveti için mil ile gövde arasındaki bağıl hız kullanılır. Taban hareketi önceden tanımlanır. Geri etki, kablo torku, eksen sınırları, statik sürtünme ve aktarma boşluğu modellenmedi.

| Durum | Pitch RMS (mrad) | Roll RMS (mrad) |
|---|---:|---:|
| Serbest mil, açık devre varsayımı | 0,01089 | 0,00919 |
| Serbest mil, sıfır uç gerilimi varsayımı | 0,06839 | 0,05062 |
| Sabit PID | 0,09424 | 0,07371 |
| Mamdani PID | 0,09353 | 0,07287 |

Bu tabloda iki aktif denetleyicinin ortalama RMS değerleri birbirine yakındır. Önceki tabloyla aradaki büyük değişimde mekanik denklemler de değişmiştir. Bu fark kontrolcü kazancı olarak yorumlanamaz. Alternatif model hâlâ tasarım varsayımıdır.

Ayrı bir deneyde başlangıç Pitch sapması +1 mrad, taban hareketi ve ölçüm gürültüsü sıfırdır. Son 0,5 saniyedeki Pitch RMS değeri serbest eksenlerde 1,00000 mrad, PID ile 0,00510 mrad ve Mamdani ile 0,00305 mrad oldu. Titreşim geçirgenliği ve başlangıç yönünü düzeltme farklı görevlerdir.

## Yeniden üretim ve açık işler

Proje kökünde önce `run_gimbal()`, ardından `Gimbal_Yon_Testi()` ve `Gimbal_Model_Karsilastir()` çalıştırılır. Son fonksiyon her çalıştırmada `results` altında ayrı bir klasör açar. HTML ve CSV çıktıları yalnızca yerel değerlendirme içindir.

- Mekanik tasarım tamamlandığında aktarma biçimi, atalet tensörü ve eksen konumları karşılaştırılacak.
- Motor ve sürücünün devre dışı davranışı belirlenecek.
- İlk üç mod, sınır koşulları ve mod şekilleriyle birlikte [FEA kaydı](fea_ve_revizyon_akisi.md) üzerinden incelenecek.
- Kontrolcü sonuçları aynı mekanik koşullarda ve bağımsız girişlerde yeniden değerlendirilecek.

Bu not yalnızca simülasyon sonuçlarını kapsar. Donanım ve standart uygunluğu doğrulanmamıştır.

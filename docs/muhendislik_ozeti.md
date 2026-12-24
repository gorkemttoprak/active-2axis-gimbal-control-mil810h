# Deney tasarımı ve sınırlar

## Hangi soruyu ölçüyoruz?

Sıfır bakış referansında mekanik izolasyon ile denetleyicinin etkilerini ayrı ölçüyoruz. A ve B sabit PID, C ve D Mamdani, E ve F Sugeno kullanır. Her çiftte önce izolatör kapalı, sonra açıktır. Aynı tohumdaki altı koşul taban hareketini ve gürültü dizisini bellekteki aynı kayıttan alır. Başlangıç durumları sıfırdır.

Bu sürümde otomatik kazanç araması yoktur. Parametreler değiştirilecekse ayar kayıtlarını ve son değerlendirme kayıtlarını ayırın. Üç tohum, tek bir taban hareketi için gürültü değişimini gösterir. Farklı yüzeyleri, sıcaklıkları veya araçları temsil etmez.

## Hareket ve elektrik modeli

Her eksende açı, açısal hız ve akım bulunur. Eksenler simetrik viskoz bağlaşım üzerinden birbirini etkiler. Parametre deneysel bir varsayımdır. Tam rijit gövde dinamiği ve açılara bağlı ataletler modellenmemiştir.

- Açı türevi açısal hızdır.
- J × hız türevi = Kt × akım − B × hız − bç × diğer eksen hızı.
- L × akım türevi = komut gerilimi − R × akım − Ke × hız.
- Pitch ataleti 0,0017 kg·m² ve Roll ataleti bunun 1,15 katıdır. J toplam varsayılan değerdir. 300 g yük ikinci kez eklenmez.
- LOS, motorun bağıl açısı ile iletilen taban açısının küçük açı toplamıdır. Taban hareketinin motora atalet torku olarak geri etkisi bulunmaz.

İzolatörün açısal geçirgenliği (2ζωs + ω²)/(s² + 2ζωs + ω²) ile yaklaşık modellenir. 8,5 Hz ve ζ = 0,30 seçimi ölçüm gerektirir. Gerçek tel halatın histerezisi ve genliğe bağlı davranışı kapsam dışıdır.

IMU için ikinci dereceden açı ölçüm filtresi kullanılır. Doğal açısal frekans 140 rad/s, sönüm oranı 0,70. Açısal rastgele yürüyüş 0,15 derece/√saat kabul edilir. Gürültü, açı filtresi çıkışına eklenen birikimli süreçtir.

## Zaman çözümü ve kontrol

Kontrol periyodu 1 ms. Komut gecikmesi 1,5 ms. Girişlerin örnekler arasında sabit kaldığı varsayımıyla motor, filtreler ve izolatör matris üsteliyle ilerletilir. İlk yarım adımda iki örnek önceki, ikinci yarıda bir örnek önceki komut kullanılır. Ayrı bir test, aynı kontrol periyodunda RK4 alt adımlarını küçülterek farkı hesaplar.

PID başlangıç kazançları 38, 16 ve 2,4. Türev filtresi 300 rad/s, gerilim sınırı ±24 V, geri hesaplamalı integral düzeltmesi 12,5 s⁻¹. 0,50 A sürekli akım için izleme eşiğidir. Akım fiziksel denklemden gelir. Aktif akım sınırlayıcısı veya sıcaklık modeli bulunmaz. R × I_rms² bakır kaybı tahminidir. Örnekler arasındaki tepe değerler daha yüksek olabilir.

Mamdani denetleyici, önceki README'deki 49 üçlü kuralı kullanır. Hata ve türevinin sınırları ±0,002 rad ve ±0,050 rad/s. Üçgen üyelikler, min ile kesme, max ile birleştirme ve 121 noktalı ağırlık merkezi hesabı uygulanır. Kazanç değişim ölçekleri 26, 8 ve 1,8 olarak seçilmiştir. Bu ölçekler ayar varsayımıdır. Sıfır hatada eski tablonun merkez kuralı ΔKd = −0,6 üretir. Sugeno seçeneği eski MATLAB hesabının Gauss üyeliklerini, çarpım ağırlıklarını ve sabit kural çıktılarını korur. İki yöntem de çevrim içindeki gerilimi değiştirir.

[Üç çıkışlı Mamdani dosyası](../results/scheduler_mamdani.fis) dışa aktarılan kopyadır. Harici kullanımda girişleri tanımlı aralığa kırpın ve ağırlık merkezi için 121 nokta seçin. Eski models/gimbal_fis.fis tek gerilim çıkışına sahiptir. Sayısal testler iki dosyayı da okumadan aynı kural kaynağını doğrudan kullanır.

## Girdi ve ölçümler

- 5 s uzunluğundaki kayıtta 24 ve 37 Hz sinüslerin genlikleri 4,5 ve 3,2 mrad. 1,50 ve 3,25 s merkezli iki Gauss zarflı geçici sinüsün katsayıları +18 ve −16 mrad, frekansları 28 ve 32 Hz. Zarf genişliği 0,045 s. Roll girdisi 7 ms geciktirilmiş ve 0,85 ile çarpılmıştır. Bu oran yalnızca taban girdisi içindir.
- RMS, tepe açı ve spektrum hesapları 0,5 s dahil, 5 s hariç aralıkta yapılır. Elektrik ve tork değerleri başlangıcı da kapsar. Gerilim doygunluğu komut adediyle, sürekli akım eşiği üstü süre saniyeyle verilir.
- Her darbe için başlangıç düzeyi, darbe merkezinden dört zarf genişliği önce biten 0,5 s kaydın RMS değeridir. Toparlanma zamanı, darbe merkezinden sonra ilk tam 100 ms penceresinde bu düzeyin %110 eşiğine inme süresidir. Bu ölçü kalıcı yerleşme süresini garanti etmez.
- Tek taraflı periyodogram ortalaması çıkarılmış açı kaydı ve periyodik Hann penceresi kullanır. 15–45 Hz bastırması, taban ve LOS bant güçleri oranının 10 log10 değeridir. Pozitif değer bastırma anlamına gelir.
- 3° yatay görüş ve 1920 piksel genişlikten eşdeğer odak uzaklığı hesaplanır. Kare piksel varsayımıyla Pitch için f × tan(açı) kullanılır. Optik eksen etrafındaki Roll için merkezden 960 piksel uzakta yay uzunluğu alınır. Bunlar iki ayrı görüntü hareketi tahminidir. Poz süresine bağlı bulanıklık ayrıca modellenmelidir.
- Faz ve kazanç marjları, sabit PID için sürekli zamanlı tek eksenlerde ilk geçişlere göre hesaplanır. Doğrusal olmayan, örneklemeli ve bağlaşık sistemin kararlılığı için ayrıca değerlendirme gerekir.

## Sürüm ve sorumluluk

Bu sürümün kapsamı denetleyici, simülasyon, karşılaştırma ve raporlamadır. CAD, malzeme verisi, montaj ve sonlu elemanlar sonuçları ayrı doğrulama girdileridir. Laboratuvar ve saha doğrulaması yapılmadı. Sonuçları paylaşırken kullanılan yazılımı, deney kimliğini, kayıt penceresini ve kod revizyonunu birlikte belirtin.

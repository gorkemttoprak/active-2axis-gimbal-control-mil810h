# CAD ve sonlu eleman verilerinin kullanımı

1. CAD revizyonunu, yükü, malzemeyi, kütle merkezini, eksenleri ve ataletin referans noktasını kaydedin. Mevcut cad_imports/parca_notlari.csv başlangıç verisidir. Bir parça ataleti ile toplam eksen ataletini karıştırmayın.
2. Sonlu elemanlar modelinde sınır koşullarını, bağlantıları, ağ yakınsamasını ve mod şekillerini gözden geçirin.
3. cad_imports/solid_fea_ozet.csv içindeki ilk iki alan parca_veya_mod ve frekans_hz olmalıdır. Başlığı ve beş sütunu koruyun. Mod_1, Mod_2 ve Mod_3 adlarını kullanın. Alt çizgiyle açıklama eklenebilir. Sayılarda ondalık nokta ve ayırıcı olarak virgül kullanın. İlk iki alanı tırnaksız yazın.
4. run_gimbal komutunu çalıştırın. Eksik ya da sıfır frekans PENDING, geçersiz satırlar INVALID durumuyla raporlanır. Üç pozitif değer varsa COMPARISON_ONLY görünür. Bağıl fark % olarak 100 × (eşdeğer model − FEA) / FEA şeklindedir. Mod şekillerinin eşleştiğini elle doğrulayın.
5. Üç kütleli referans ile kontrol modelindeki tek izolatör farklı yaklaşımlardır. Referans frekansları kontrol hesabına otomatik aktarılmaz. Gerilme ve yer değiştirme verileri mühendislik incelemesi gerektirir.

## Simulink ve Simscape

Mevcut models/simscape/gimbal_cad_simscape.slx dosyası basamak, transfer fonksiyonu ve çıkış içeren bir taslaktır. Sayısal deney bunu çalıştırmaz. Güvendiğiniz bir Multibody Link XML dışa aktarımı ve ona ait geometri varsa MATLAB'da isteğe bağlı olarak aşağıdaki komutlar kullanılabilir.

~~~matlab
addpath('scripts')
info = run_sim_check();
file = import_cad_simscape('cad_imports/assembly.xml');
~~~

İçe aktarma ayrı adla kayıt yapar. Aktarım hatası olursa betik durur. Taslak dosyanın üzerine yazmaz. Geometri, birimler, mafsal eksenleri ve yük doğrulanana kadar içe aktarılan modeli deneysel kanıt olarak kullanmayın.

# Güç analizi - ilk örneklem büyüklüğü simülasyonu (Intent eksi Action, B1)

> **VARSAYILAN PARAMETRELER ALTINDA SİMÜLASYON (MODEL TAHMİNİ / SENTETİK). Çalışma verisi
> değildir.** Aşağıdaki hiçbir varyans, etki büyüklüğü ya da kayıp oranı ölçülmedi. Bu belge
> "hangi N yeterli" sorusunu yanıtlamaz; "hangi varsayım altında hangi N savunulabilir"
> sorusunu yanıtlar. Öneri metni de (bölüm 5.3) hiçbir bütçenin yeterli olduğunu iddia etmiyor.

Kaynaklar: `power_sim.py` (betik), `POWER_TABLES.md` (okunur tablolar), `power_grid.csv`,
`min_n.csv`, `mde_ci.csv`, `type1_check.csv`, `missingness_sensitivity.csv`, üç şekil
(`fig_*.png`), `run_log.txt`. Yeniden üretim: `python3 power_sim.py` (seed 20261209).

## Ne simüle edildi

- Tasarım: katılımcı içi, mesaj başına 8 robot yürüyüşü (2 taraf x 4 tekrar). Birincil
  karşılaştırma: B1 (yön kelimesinden 1,5 s sonraki işaretli yanal yer değiştirme, metre)
  üzerinde I eksi A, iki yönlü test, alfa 0,05.
- Izgara: gerçek |I-A| {0; 0,02; 0,03; 0,05; 0,08; 0,10} m; katılımcı içi yürüyüş SS'si
  {0,05; 0,08; 0,12} m; etkinin katılımcılar arası SS'si (rastgele eğim) {0; 0,03; 0,06} m;
  N {12, 18, 24, 36, 48, 60}; kullanılabilir B1'i olmayan yürüyüş oranı {%0, %15, %30};
  B1'e eklenen izleme gürültüsü SS'si {0; 0,02; 0,04} m. Toplam 2916 hücre, hücre başına 4000
  tekrar (güç için Monte Carlo standart hatası en fazla 0,008); tip-I kontrolü 20000 tekrar.
- Analiz: `statsmodels` kurulu olmadığı için MixedLM kullanılmadı. Yerine katılımcı başına
  I-A ortalama farkı üzerinde tek örneklem t-testi kullanıldı. Tam ve dengeli veride bu,
  katılımcı kesişimi + rastgele mesaj eğimi içeren karma modelin I-A testiyle aynıdır; eksik
  yürüyüş varken yaklaşıktır (katılımcılar eşit ağırlıklanır; biraz verim kaybı, yanlış pozitif
  artışı yok). Öneride sayılan ortak değişkenler (taraf, ön-uyaran konumu, maruz kalma sırası)
  modellenmedi.

## Neden her varyans bir varsayım

Öneri açıkça söylüyor: yayımlanmış bir standart hatadan geri hesaplanan SS, bizim kişi /
rastgele eğim varyansımızı belirleyemez, üstelik metrik de farklı. Elimizde tek bir gerçek
katılımcı yürüyüşü yok; Gazebo provasındaki yürüyen model insan değişkenliği taşımıyor. Bu
yüzden değerler yalnızca bir duyarlılık aralığıdır. Sonucu belirleyen tek büyüklük katılımcı
farkının SS'sidir: `sqrt(eğim_SS^2 + (yürüyüş_SS^2 + gürültü_SS^2) * (1/n_I + 1/n_A))`.
Üç adlandırılmış senaryoda bu 0,025 m (iyimser), 0,054 m (merkezi) ve 0,099 m (kötümser) -
yani dört kat fark. "Merkezi" yalnızca ızgaranın ortasıdır, en olası değer değildir.
Resme bakarak yürüme planı da (yeni, protokolde yok) hızı ve muhtemelen B1'in hem etkisini
hem değişkenliğini değiştirir; bu görevle hiçbir ölçüm yapılmadı.

## Pratik okuma (hepsi varsayıma bağlı)

| Senaryo | %80 güçle saptanabilir en küçük etki: N=24 / 36 / 48 / 60 | %95 GA yarı genişliği: N=24 / 36 / 48 / 60 |
|---|---|---|
| iyimser | 0,015 / 0,012 / 0,010 / 0,009 m | 0,010 / 0,008 / 0,007 / 0,006 m |
| merkezi | 0,033 / 0,026 / 0,022 / 0,020 m | 0,023 / 0,018 / 0,016 / 0,014 m |
| kötümser | 0,059 / 0,047 / 0,041 / 0,036 m | 0,041 / 0,033 / 0,029 / 0,025 m |

- **Etki 0,08 m veya daha büyükse:** 81 varyans senaryosunun hepsinde N = 24 ile %80 güç var
  (en kötü durumda gereken N: %80 için 14, %90 için 19).
- **Etki 0,05 m ise:** N = 24, 81 senaryonun 71'inde; N = 36 hepsinde %80 gücü veriyor (en
  kötü durumda %80 için 33, %90 için 43). Yani 0,05 m hedefi için N = 36 ızgaranın tamamında,
  N = 48 %90 güçle savunulabilir.
- **Etki 0,03 m ise:** %80 güce ulaşan senaryo sayısı N = 24/36/48/60 için 26/37/56/70 (81
  üzerinden). Merkezi senaryoda N yaklaşık 28 (%80) ve 37 (%90); kötümserde 87 ve 116.
  N = 60 bile ancak varyanslar merkezi düzeyde ya da altındaysa yeter.
- **Etki 0,02 m ise:** yalnızca iyimser köşede ulaşılabilir (merkezi: %80 için N = 60,
  kötümser: 193). Bu büyüklükte bir etki için hiçbir bütçe savunulamaz.
- Kayıp oranının kendisi ikincil: rastgele %30 kayıp, katılımcı farkının SS'sini yalnızca
  yürüyüş-gürültü bileşeni üzerinden büyütür. Belirleyici olan yürüyüş SS'si ve eğim SS'sidir.
- P yürüyüşlerinin daha sık durması I-A karşılaştırmasını etkilemez (P bu karşılaştırmaya
  girmez). Tehlikeli olan, kaybın **hem mesaja hem sonuca** bağlı olmasıdır: I yürüyüşlerinde
  %25, A'da %5 kayıp ve robota doğru hareket eden yürüyüşlerin daha sık kaybolduğu modelde
  tahmin +0,0125 m yanlı çıkıyor ve gerçek etki sıfırken yanlış pozitif oranı N = 24'te 0,19,
  N = 60'ta 0,42 oluyor (N büyüdükçe kötüleşir). Kayıp eşit oranlıysa aynı mekanizma neredeyse
  yansız (en fazla +0,004 m).

## Analiz koduna ilişkin bulgu

Tip-I kontrolünde katılımcı-farkı testi 0,047-0,053 aralığında kaldı (nominal 0,05). Yalnızca
katılımcı kesişimi içeren model ise - `analysis/compute_measures.py --main-study` şu an bunu
kuruyor: `b1_m ~ message + side + trial_order + (1|participant)` - etkinin kişiden kişiye
değiştiği her durumda yanlış pozitif üretiyor: eğim SS'si 0,03 m iken 0,07-0,18, 0,06 m iken
0,12-0,36. Önerinin istediği rastgele mesaj eğimi ana çalışmadan önce koda eklenmeli; bu
simülasyondaki güç değerleri eğimli modele aittir, mevcut koda değil. (Buradaki "yalnızca
kesişim" sonucu, katılımcı sabit etkili EKK ile hesaplandı; karma modelin kendisi
çalıştırılmadı.)

## Pilot neyi ölçmeli

1. **Katılımcı içi yürüyüş SS'si:** her katılımcı ve mesaj için B1'in tekrarlar arası SS'si
   (`measures_participant_message.csv` içindeki `b1_sd_m`). En az mesaj başına 8 yürüyüş.
2. **İzleme gürültüsü tabanı:** robotsuz (catch) yürüyüşlerdeki sözde-B1 SS'si (`catch_sd_dy_m`)
   ve durağan hedefle B1 gürültüsü; yürüyüş SS'sinin ne kadarının ölçüm olduğunu ayırır.
3. **Etkinin kişiler arası yayılımı:** katılımcı başına I-A farkları ve bunların SS'si. 6-10
   kişiyle bu SS çok belirsiz kalır (8 kişide %95 aralık kabaca 0,66-2,0 katı); bu yüzden N
   kararı nokta tahminine değil aralığın üst ucuna göre verilmeli.
4. **Kayıp:** mesaj başına atanan / uyaran verilen / B1'i kullanılabilir yürüyüş sayıları ve
   kayıp nedeni (güvenlik duruşu, geç tetikleme, izleme boşluğu); güvenlik duruşundan önceki
   yanal hareket yönü (kaybın sonuca bağlı olup olmadığı).
5. **Resim göreviyle yürüme hızı ve B1 dağılımı:** yeni görev protokole girecekse SS'ler bu
   görevle ölçülmeli; rakam koduyla ölçülen değerler taşınamaz.
6. **Dağılımın biçimi:** B1 çift tepeli mi (kimi kaçınıyor, kimi tepki vermiyor)? Simülasyon
   normal dağılım varsayıyor.

Pilot etki büyüklüğü güç hesabına **konmamalı** (6-10 kişide çok gürültülü ve seçilim yanlı);
hedef etki, "pratikte anlamlı en küçük yer değiştirme" olarak ekipçe önceden belirlenmeli.
Pilot verisi gelince varyans değerleri `power_sim.py` başındaki listelere yazılıp betik
yeniden çalıştırılır.

## Sınırlar

Normal dağılım; ortak değişkenler, taraf yanlılığı, öğrenme / alışma eğilimi ve yürüyüşler
arası korelasyon yok; çekilen katılımcı yok; MixedLM yerine yukarıda tanımlanan yaklaşım;
kapalı form ile simülasyon arasındaki en büyük güç farkı 0,023. Bunların çoğu gerçek gücü
buradaki değerlerin altına çeker.

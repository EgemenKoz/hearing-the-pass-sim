# Robot ölçüm listesi (insansız)

Tarih: 2026-12-09. Koridor boş olacak, biri acil durdurma düğmesinde duracak. Geçiş kontrolcüsü insanla koşulmayacak: iki güvenlik düzeltmesi henüz bitmedi (`GAZEBO_PROVA_RAPORU.md`, `SAHTE_ROBOT_BULGULARI.md`).

Her ölçümü üç kez alın, üçünü de yazın. Sonuçlar `config/experiment.yaml` içindeki `MEASURE` işaretli yer tutucuların yerine geçecek.

## 1. Komut gecikmesi (en önemlisi)

- **Ne:** `/cmd_vel` komutu ile tekerin hızlanmaya başlaması arasındaki süre. Ayardaki `robot.actuation_lag_s: 0.2` ölçülmemiş bir yer tutucu.
- **Neden:** Model tahminine göre 0,80 m/s'de köşe ile duvar arası gecikme 0,2 s iken 7 cm, 0,3 s iken 2 cm, 0,4 s iken negatif. 0,3 s'yi geçerse şimdiki geçiş yolu güvenli değil.
- **Nasıl:** Hız ölçümü (madde 2) sırasında kayıt alın, sonra komutun ve odometrinin hız eğrilerini karşılaştırın:
  ```
  rosbag record -O lag.bag /cmd_vel /odom
  ```
  `measure_robot_speed.py` ayrıca komut ve odometri hızını CSV'ye yazıyor; o dosya da yeter.
- **Yazılacak:** komut adımı ile odometri hızının yüzde 10'a ve yüzde 63'e ulaşması arasındaki süreler (saniye). CSV ya da bag dosyasını saklayın.

## 2. Gerçek en yüksek hız, ivme, fren mesafesi

- **Nasıl:** yalnızca roscore ve motor sürücüsü çalışırken (geçiş kontrolcüsü kapalı):
  ```
  scripts/robot_session.sh speed --speed 0.5 --distance 2.0                  # önce yumuşak deneme
  scripts/robot_session.sh speed --speed 0.8 --distance 3.0                  # şimdiki sınırda
  scripts/robot_session.sh speed --speed 1.0 --distance 3.0 --i-understand   # gerçek doyma hızı
  ```
  Script onay ister (YES), herhangi bir kumanda düğmesi ya da Ctrl+C ile durur.
- **Yazılacak:** ulaşılan seyir hızı, ölçülen ivme, durma mesafesi (script basar). Sağ teker takıldı mı, robot düz gitti mi (3 m sonunda yana sapma kaç cm).

## 3. LiDAR'ın robot üzerindeki konumu ve açısı

- **Ne:** `tracking.lidar_x` ve `tracking.lidar_yaw` (ikisi de 0.0 yer tutucu).
- **Neden:** Model tahminine göre 15 cm konum hatasında her yürüyüş "katılımcı yanlış mesafede" diye reddediliyor; 2 derece açı hatasında duvar payı sıfıra inebiliyor.
- **Nasıl:** şerit metreyle LiDAR'ın optik merkezinin, robotun taban merkezine (dört tekerin ortası, yerde) göre ileri-geri ve sağ-sol uzaklığını ve yerden yüksekliğini ölçün. Açı için: robotu duvara paralel koyun (iki uçtan duvara uzaklığı eşitleyin), takipçiyi çalıştırın ve `wall … yaw=` değerini okuyun; sıfırdan farkı montaj açısıdır.
- **Yazılacak:** x, y, z (m), okunan yaw (derece).

## 4. Dururken duvar eşleşme kalitesi

- **Nasıl:** robot koridorun ortasında, duvarlara paralel dururken takipçinin çıktısındaki `wall y=… yaw=… q=…` satırına bakın.
- **Yazılacak:** `q` değeri (en az 10 saniye izleyin; en düşük ve tipik değer). Eşik 0,5. Sonra robotu geçiş şeridine (ortadan 0,5 m sağa ve sola) koyup tekrar okuyun.
- **Neden:** 0,5'in altındaysa duran robot bile konumunu doğrulayamaz ve her geçiş `pose_unverified` ile durur.

## 5. LiDAR'ın yakın mesafesi

- **Nasıl:** robot dururken düz bir kutuyu ya da bir kişiyi sensöre doğru yaklaştırın; takipçi çıktısından (ya da RViz'den) nesnenin kaybolduğu mesafeyi bulun.
- **Yazılacak:** nesnenin hâlâ görüldüğü en küçük mesafe (cm). Kritik değerler: geçişte yakın duvar sensöre 0,375 m, ortada kalan kişinin yüzeyi 0,23 m.

## 6. Saat farkı

- **Nasıl:** `rostopic echo -n1 /rslidar_points/header/stamp` ile `date +%s.%N` çıktısını aynı anda alın.
- **Yazılacak:** fark (saniye). Birkaç saniyelik fark her yürüyüşün reddedilmesine yol açıyor ve `robot_session.sh check` bunu sınamıyor.

## 7. Hoparlör

- **Nasıl:** `scripts/robot_session.sh sound`
- **Yazılacak:** 2,5 m önde net duyuluyor mu; motor çalışırken de duyuluyor mu.

## 8. Müze yürüyüşü temposu (robotsuz)

`MUZE_YURUYUSU_DENEME.md` içindeki beş adım: iki üç kişi, 10 m, kronometre.

## Sonuç tablosu (doldurun)

| Ölçüm | 1 | 2 | 3 | Not |
|---|---|---|---|---|
| Gecikme, yüzde 10 (s) | | | | |
| Gecikme, yüzde 63 (s) | | | | |
| Seyir hızı, komut 0,8 (m/s) | | | | |
| Doyma hızı, komut 1,0 (m/s) | | | | |
| İvme (m/s²) | | | | |
| Durma mesafesi (m) | | | | |
| 3 m sonunda yana sapma (cm) | | | | |
| LiDAR x / y / z (m) | | | | |
| LiDAR yaw (derece) | | | | |
| q, ortada | | | | |
| q, sol şerit / sağ şerit | | | | |
| En yakın görülen mesafe (cm) | | | | |
| Saat farkı (s) | | | | |
| Müze temposu, geri bildirimsiz (m/s) | | | | |
| Müze temposu, geri bildirimli (m/s) | | | | |

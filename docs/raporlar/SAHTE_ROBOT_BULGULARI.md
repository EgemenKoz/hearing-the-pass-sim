# "Sahte robot" provası: bulgular (2026-12-09)

> **Bu belgedeki her sayı SENTETİK / MODEL TAHMİNİDİR.** Robot, LiDAR, sürüş zinciri ve yürüyen
> kişi `docker/fakerobot/` altındaki sahte düğümlerle benzetildi; operatör yanıtları hazır
> metindir. Hiçbiri çalışma verisi değildir, katılımcı 906 gerçek bir katılımcı değildir.
> Sayılar kodun nasıl davrandığını gösterir, robotun ölçümü değildir.

## 1. Ne yapıldı

`TODO.md`'nin ilk gerçek koşudan önce istediği prova: **gerçek robot yolu**
(`scripts/robot_session.sh launch` = `launch/experiment_robot.launch`: `lidar_person_tracker.py`
+ `pass_controller.py` robot kipinde; `scripts/robot_session.sh session 906` = `--sim` OLMADAN
`run_session.py`) ayrı bir ROS master'da (port 11411), motor olmadan, benzetilmiş girdilerle
çalıştırıldı. Şimdiye kadar yalnızca `experiment_sim.launch` çalıştırılmıştı.

- İmajda `libgazebo_ros_robosense_gpu_laser.so` **yok** (`lidar:=rs16` kullanılamaz; indirme
  yapılmadı). Bu yüzden rospy ile sahte robot yazıldı (`fake_robot.py`).
- Sahte RS-16: 16 halka (−15°…+15°, 2° adım), 0,2° azimut, 10 Hz, 28 800 ışın, 2 cm menzil
  gürültüsü, `rslidar` çerçevesi, düzenli bulut (16 × 1800, dönüş yoksa NaN) ve **dönen tarama**:
  her sütun kendi anındaki robot/kişi konumuyla ölçülür (100 ms'lik tur; damga = tur sonu).
  Gazebo bunu modellemez; en önemli bulgu buradan çıktı.
- Sahte sürüş: `/cmd_vel` → teker hızı ölçekleme (0,80 m/s tavan) → 0,2 s saf gecikme + 0,05 s
  birinci derece gecikme → `/odom` (~27 Hz, sıfırlanmaz); 1 s komut gelmezse durur (Roboteq
  watchdog).
- Kişi: Gazebo provasındaki aynı SIM-ONLY `PersonSim`; gövde silindir (r = 0,275 m) veya kaba
  "insan" (elips gövde + sallanan bacaklar).
- Ses: `aplay -D null` (gerçek `aplay` kod yolu; robotta USB hoparlör, `audio.aplay_device`).
- **SIM-ONLY ayarlar** (SYNTHETIC demodaki gibi, geçişi mümkün kılmak için):
  `trigger.shift_start=trigger`, `trigger.trigger_gap=2.5`, yavaş yürüyen (`person_sim.v_h`
  0,35 veya 0,5). Bazı senaryolarda ayrıca `robot_pose.wall_fix_timeout_s=4.0` (neden: Bulgu 1).
- 21 senaryo, toplam ~150 yürüyüş. Çıktılar: `logs/fakerobot_SYNTHETIC_<senaryo>/`
  (`SYNTHETIC_analysis.txt`, `launch.log`, `session.log`, `rec/`, `data/P906/`).

## 2. Kısa özet

Çalışan: launch açılıyor, düğümler ve parametreler doğru, tracker kişiyi ve iki duvarı buluyor
(yürüyüş sırasında bulutların %99,9–100'ünde kişi yayımlandı, 7 m'deki yakalama yürüyüşleri
dahil), runner robot kipinde oturumu yürütüyor, tetikleme hedefin ±5 cm içinde, olaylar ve
dosyalar yazılıyor, güvenlik katmanı enjekte edilen her arızada robotu durduruyor, yürüyüşler
arasında `/cmd_vel` sessiz (joystick devralabilir). Çökme veya eksik konu görülmedi.

Çalışmayan / ilk gerçek koşuyu durduracak olanlar, önem sırasıyla:

| # | Bulgu | Sim'de görünür mü? |
|---|---|---|
| 1 | Kaydırma sırasında duvar düzeltmesi ~1 s kesiliyor → `pose_unverified` ile güvenlik durması (yazı-tura) | Hayır |
| 2 | Sürüş gecikmesi 0,2 s yerine 0,3 s ise her geçiş `wall_margin` ile bitiyor; 0,4 s'de robot duvara giriyor | Hayır |
| 3 | 0,55 m/s'de 2,5 s'lik kaydırma: 47° yönelim, köşe duvara 4 cm | Kısmen |
| 4 | LiDAR montajı ölçülmemiş: `lidar_x` 15 cm hatalıysa tüm robot yürüyüşleri reddediliyor; `lidar_yaw` 2° hatalıysa robot duvara 0 cm | Hayır |
| 5 | LiDAR saat damgası ana saatle aynı değilse tüm yürüyüşler reddediliyor | Hayır |
| 6 | Sağ teker arızası geçiş sırasında olursa robot duvara giriyor (yazılım yalnızca durdurabiliyor) | Hayır |
| 7 | Orta çizgi yakınında duran kişi: robot, kişinin dairesine değecek kadar yanında duruyor | Evet |
| 8 | Geçiş ancak kişi hedef çizgisinde durduktan sonra tamamlanıyor; merkeze dönüş hiç tamamlanmıyor | Evet |
| 9 | LiDAR kişi konumu robot dönerken 15–25 cm yanal hata veriyor; B1 için kullanılamaz | Hayır |
| 10 | Denetleyici ölürse robot 1,2 s / 0,58 m daha gidiyor; runner 45–55 s bekliyor | Kısmen |
| 11 | Küçük uyumsuzluklar (kullanılmayan `sim` parametresi, `/hri/state` hızı, SYNTHETIC etiketi yok) | – |

## 3. Bulgular

### Bulgu 1 — Kaydırma sırasında duvar düzeltmesi kesiliyor (`pose_unverified`)

- **Gözlem.** Gönderilen `robot_pose.wall_fix_timeout_s: 1.0` ile (`config/experiment.yaml:157`):
  - `base055` (0,55 m/s, 10 yürüyüş): 4 sol geçişin 4'ü güvenlik durması (2 `pose_unverified`,
    2 `wall_margin`), 4 sağ geçişin 4'ü tamamlandı.
  - `base080` (0,80 m/s): 4 sol geçişin 3'ü `pose_unverified`, sağ geçişler tamamlandı.
  - `seam180` (tarama dikişi arkada): 3 yürüyüşün 3'ü `pose_unverified` (sağ geçiş dahil).
  - Kaydırmanın ilk yarısında duvar düzeltmeleri arasındaki boşluk **0,9–1,1 s**, zaman aşımı
    1,0 s. Sonuç 100 ms'lik tarama adımına bağlı yazı-tura; hangi tarafın düştüğü tarama yönüne
    ve dikişe bağlı. T4 kabul ölçütü "sol ve sağ ayna görüntüsü" sahte dünyada sağlanmıyor.
  - Durma t0'dan önce geliyor: mesaj yarıda kesiliyor, B1 yok.
- **Kök neden.** RS-16 bir turu 100 ms'de atar. Robot dönerken iki duvar farklı anlarda ölçülür
  ve paralel görünmez; uyum kalitesi düşer (`src/hearing_pass/lidar.py:464-467`). Çevrimdışı
  ölçüm (aynı tracker kodu): dönüş hızı 0 → kalite 0,68; 0,25 rad/s → 0,50; 0,5 → 0,38;
  1,0 → 0,20. Eşik `wall_q_min` 0,5 (`lidar.py:562`). Anlık tarama ile (Gazebo gibi) kalite her
  hızda 0,68 kalıyor. Yani ~0,25 rad/s üstünde düzeltme yayımlanmıyor; kaydırmada dönüş hızı
  0,7–1,0 rad/s. Zaman aşımı kontrolü: `src/hearing_pass/trial_logic.py:1176-1179`.
- **İkincil etki.** Yayımlanan uyumlar taramanın ortasına aittir ama tur sonu damgasıyla
  yayımlanır (`scripts/lidar_person_tracker.py:212`); denetleyici damga anındaki pozla
  karşılaştırır (`scripts/pass_controller.py:332`). Yönelim hatası ≈ −2,9° × dönüş hızı (rad/s).
- **Öneri (takım kararı, kod değişikliği gerekir).** Seçenekler: zaman aşımını kaydırma süresini
  kapsayacak şekilde büyütmek (sahte dünyada 4,0 s ile 0,80 m/s'de iki taraf da tamamlandı);
  kaydırmayı uzatıp dönüş hızını düşürmek; bulutu odometri dönüş hızıyla düzeltmek (de-skew);
  damgayı tur ortasına çekmek. Hangisi seçilirse seçilsin kuru koşuda `trial_end.wall_fixes` ve
  1 Hz tracker satırındaki `wall … Hz` izlenmeli.
- **Belirsizlik.** Gerçek sürücünün tur dikişinin yönü ve damga kuralı bilinmiyor (sahte: dikiş
  önde, damga tur sonu). Robotta bir bulutun `timestamp` alanına veya sütun sırasına bakılmalı.

### Bulgu 2 — Sürüş gecikmesine aşırı duyarlılık

- `robot.actuation_lag_s: 0.2` bir yer tutucudur (`config/experiment.yaml:62`, TODO: ölçülecek).
- Sahte dünyada 0,80 m/s, 2,5 s kaydırma:
  - 0,2 s + 0,05 s: en küçük gerçek köşe–duvar boşluğu 0,07 m, geçişler tamamlanıyor (`base080w`).
  - 0,3 s + 0,05 s (`lag03`): 4 geçişin 4'ü `wall_margin`, gerçek boşluk **0,02 m**.
  - 0,4 s + 0,15 s (`lag04`): 4 geçişin 4'ü `wall_margin`, gerçek boşluk **−0,18 m** (köşe
    duvarın içinde; sahte dünyada çarpışma fiziği yok). Durma 1,27 s / 0,45 m sürdü: `wall_margin`
    durması teması önlemiyor.
- Deponun kendi modeli (`trial_logic.follower_wall_clearance`, birinci derece gecikme) aynı yönü
  veriyor: 0,80 m/s / 2,5 s için gecikme 0,2 → 0,078 m; 0,3 → 0,049; 0,4 → 0,015; 0,5 → −0,031.
  0,55 m/s / 3,6 s için 0,6 s gecikmede bile 0,042 m.
- **Öneri.** Gecikme ölçülmeden (`/cmd_vel` ve `/odom` bag'i) hiçbir kaydırma denenmemeli.
  Daha uzun `shift_duration` / `return_duration` belirgin biçimde daha dayanıklı.

### Bulgu 3 — 0,55 m/s'de 2,5 s'lik kaydırma kullanılamaz

- `base055w` (20 yürüyüş, zaman aşımı 4,0 s): 8 sol geçişin 8'i `wall_margin`; sağ I/A
  geçişlerinin 6'sı tamamlandı. Gerçek yönelim 47–48°, dönüş hızı 1,0 rad/s'de doyuyor, gerçek
  köşe–duvar boşluğu iki tarafta da **0,04 m** (durma eşiği). `validate()` bunu yalnızca uyarı
  olarak veriyor (0,055 m tahmin).
- `long055` (0,55 m/s, kaydırma/dönüş 3,6 s, gönderilen 1,0 s zaman aşımı): I_L, A_R, I_L
  tamamlandı, yönelim 30°, boşluk 0,09 m. Duvar düzeltme boşluğu yine 0,9–1,0 s (Bulgu 1 sürüyor).
- **Öneri.** Ölçülen hız 0,55 m/s ise `robot.shift_duration` / `return_duration` ≥ 3,6 s
  (koridor uzunluğu bütçesiyle birlikte, protokol §3.6).

### Bulgu 4 — LiDAR montajı ölçülmeden çalışmaz

- `tracking.lidar_x` / `lidar_yaw` yer tutucu (0, 0) (`config/experiment.yaml:132,135`).
- `mount` (gerçek LiDAR 0,15 m önde, 2° dönük): robot yürüyüşlerinin 3'ü de **reddedildi**:
  "start placement check: participant 1.84 m ahead of the robot, expected 2.00 m". Mesaj robotun
  yerini işaret ediyor, LiDAR montajını değil; operatör robotu geri çekmeye çalışır.
- `mountyaw` (yalnızca 2° dönüklük, 0,80 m/s): denetleyicinin yönelim hatası ortalama 2,0°;
  4 robot yürüyüşünden 1'i tamamlandı; bir sağ geçişte gerçek köşe–duvar boşluğu **0,00 m**;
  bir yürüyüş `person_stale` ile bitti.
- **Öneri.** `docs/ROBOT_SETUP.md` §1.3 adımları (duvar yönelimi 0,0°, kişi 1–4 m işaretlerinde)
  ilk koşudan önce zorunlu; yönelim toleransı 1°'den küçük olmalı.

### Bulgu 5 — LiDAR saat damgası

- `clock_behind` (−5 s) ve `clock_ahead` (+5 s): her robot yürüyüşü `request_invalid` ile
  reddedildi ("no fresh person estimate … no LiDAR wall fix in the last 1.0 s").
- İleri saatte log açık: "/person_pose stamped 4.984 s in the future: dropped (… use_lidar_clock
  must be false)". Geri saatte yalnızca "person_pose is 5.01 s old on arrival" uyarısı var.
- İki durumda da tracker'ın 1 Hz satırı normal görünür (kişi ve duvar bulunuyor).
- **Öneri.** Robotta `rostopic echo -n1 /rslidar_points/header` damgası `date +%s` ile
  karşılaştırılmalı; `robot_session.sh check` bunu denetlemiyor.

### Bulgu 6 — Sağ teker arızası (2026-12-07'de görülen)

- `faults`, yaklaşma sırasında sağ teker 1 s duruyor: robot 58,7° döndü; durma dolaylı geldi
  (0,50 s sonra `person_stale`, çünkü tracker kişiyi kaybetti).
- `faults3`, 0,80 m/s'de sağ şeritte (duvara 15 cm) sağ teker 0,5 s duruyor: 0,19 s sonra
  `wall_margin`, ama gerçek köşe–duvar boşluğu **−0,16 m**.
- Yazılım bu arızayı önleyemez. TODO'daki "düzeltilene kadar katılımcı yok" kuralı geçerli.

### Bulgu 7 — Dar koridor: duran kişi

- `faults3` yürüyüş 1 (P_L, kişi x = 2,0'da duruyor, y ≈ −0,07; 0,80 m/s): robot sola kayıyor,
  kişi yan koruma bandının kenarında (yanal boşluk 0,07–0,10 m). Bölge geç tetikleniyor
  (tahmini kenar mesafesi 0,196 m), durma 0,36 m sürüyor. Robot dururken gerçek kenar mesafesi
  **−0,01 m** (denetleyicinin kendi tahmini +0,017 m): robotun yanı kişinin 0,275 m'lik
  dairesine değiyor.
- Diğer P yürüyüşlerinde durma anındaki gerçek mesafe 0,10–0,46 m.
- Bu, protokol §3.2'deki "ortadaki kişiyle boşluk 0,00 m" sonucunun sahte dünyadaki karşılığı.
  `safety.side` 0,10 m (`config/experiment.yaml:91`) ileriye dönük değil; kişi bandın tam
  kenarındaysa durma mesafesi kadar geç kalıyor. Takım kararı: `safety.side`, `robot.offset`.

### Bulgu 8 — Geçişin tamamlanması ve dönüş

- Tamamlanan 15 yürüyüşün 14'ünde `pass_complete`, kişi **hedef çizgisinde durduktan sonra**
  geldi (robot x ≈ 6,1–6,2); birinde kişi 4,95 m'de 0,20 m/s ile yürüyordu.
- Hiçbirinde merkeze dönüş tamamlanmadı (`return_complete: false`). Robot x = 6,57–6,70'te,
  geçiş şeridinde duruyor: 0,80 m/s'de y = ±0,50, yönelim ~4°; 0,55 m/s / 2,5 s'de y ≈ ∓0,40,
  yönelim **35–44°**; 3,6 s'de ~20°. Operatör robotu duvar dibinden, açılı konumdan
  joystick'le geri almak zorunda.
- 0,80 m/s ve 0,5 m/s yürüyüşte tetik kişi x = 2,7–3,7'de geldi; 6 tamamlanan yürüyüşün 3'ünde
  kişi t0 + 1,5 s'de zaten hedefte duruyordu (B1 penceresi kesit dışında).
- Gönderilen yapılandırmayla (`shipped`, yürüyen 1,0 m/s): 3 robot yürüyüşünün 3'ü `no_trigger`.

### Bulgu 9 — `/person_pose` doğruluğu ve gecikme

Hata = tahmin − benzetilmiş gerçek, `base_link` içinde, bulut damgası anında. Boyuna = robotun
ileri ekseni, yanal = sol-sağ.

| Senaryo | Eksen | Ortalama | Ort. \|hata\| | %95 \|hata\| | En büyük |
|---|---|---|---|---|---|
| Silindir, 0,55 m/s (`base055w`, n = 3238) | boyuna | −0,013 m | 0,021 m | 0,044 m | 0,150 m |
| | yanal | −0,002 m | 0,013 m | 0,065 m | 0,239 m |
| Silindir, 0,80 m/s (`base080w`, n = 1441) | boyuna | −0,010 m | 0,028 m | 0,061 m | 0,081 m |
| | yanal | 0,000 m | 0,014 m | 0,068 m | 0,191 m |
| "İnsan" gövde, 0,55 m/s (`human055`, n = 1615) | boyuna | +0,103 m | 0,115 m | 0,158 m | 0,270 m |
| | yanal | +0,018 m | 0,032 m | 0,120 m | 0,241 m |

- Silindirde menzile göre (`base055w`): 2 m altı yanal %95 0,046 m; 4 m üstü boyuna ortalama
  −0,031 m, yanal %95 0,009 m.
- En büyük yanal hatalar (0,15–0,24 m) robotun döndüğü anlarda: tahmin gerçeği tam bir tarama
  (100 ms) geriden izliyor (dönüş hızı × 0,1 s × menzil). Yürüyüş sırasında 0,15 m üstü aykırı
  değer: 3238'de 77.
- "İnsan" gövdede boyuna +0,10 m sapma (`surface` yöntemi gövde derinliğini yarıçap sanıyor);
  tetik anındaki gerçek aralık 2,34–2,38 m (hedef 2,50; kuru koşu ölçütü ±15 cm'in sınırında).
  2 m altında yanal ortalama +0,074 m.
- Koridor çerçevesinde (`trial_##.csv`, tracker + robot pozu), silindir 0,55 m/s: boyuna %95
  0,037 m, yanal %95 0,056 m, en büyük 0,248 m. Robot pozu: x %95 0,019 m, y %95 0,010 m,
  yönelim %95 1,8°, en büyük 4,4°.
- Duvar uyumu (yürüyüş sırasında): y %95 0,005 m, yönelim %95 0,8°, en büyük 2,8°.
- **Gecikme.** Alış − damga: ortalama 0,022 s, %95 0,035–0,039 s, en büyük 0,15 s. Damgadan
  önceki etkin ölçüm yaşı 0,05–0,07 s. Gerçek konumdan yayımlanan poza toplam ≈ **0,07–0,09 s
  (ortalama), 0,09–0,11 s (%95)**; buna 20 Hz denetim döngüsünün 0–0,05 s'si eklenir. Tracker
  işlem süresi tarama başına 6–12 ms (dizüstünde; Orin'de ölçülmedi).
- **B1.** Robotun LiDAR tahmininden hesaplanan B1 ile gerçek arasındaki fark: `base055w` n = 8,
  ortalama −0,041 m, en büyük 0,093 m; `base080w` n = 8, ortalama −0,031 m, en büyük 0,099 m.
  `shift_start=trigger` ile B1 penceresi robotun döndüğü ana denk geliyor.
  `analysis.person_source: robot` yedeği santimetre ölçeğinde B1 için **kullanılamaz**; kamera
  şart.

### Bulgu 10 — Düğüm ölümü

- `kill_controller` (`pass_controller` SIGKILL, 0,55 m/s): hiçbir olay yok; robot yalnızca sürüş
  watchdog'uyla durdu: **1,18 s, 0,58 m**. roslaunch "process has died" yazıyor, yeniden
  başlatmıyor (`launch/experiment_robot.launch:53`, `required="false"`). Runner `trial_end`'i
  `trial_timeout_s` + `--end-margin` kadar bekliyor (burada 45 s, varsayılanla 55 s), sonra
  "no trial_end from the controller; outcome = timeout".
- `kill_tracker`: 0,25 s sonra `person_stale`, robot 0,86 s / 0,36 m'de durdu; sonraki yürüyüş
  açık bir mesajla reddedildi. Tracker da yeniden başlatılmıyor (`:43`).

### Bulgu 11 — Küçük uyumsuzluklar

- `launch/experiment_robot.launch:56`, `<param name="sim" value="false"/>`: `pass_controller.py`
  `~sim` parametresini hiç okumuyor (ROBOT_SETUP "Contract notes" 8 onu sayıyor). Zararsız artık.
- `/hri/state` duvar saatiyle ortanca **6,7 Hz** (belgede 10 Hz): `scripts/pass_controller.py:582`
  eşiği 20 Hz döngüde titreşimle çoğu kez üçüncü adıma kayıyor. Tracker'ı etkilemedi.
- Robot kipinde test katılımcısını işaretlemenin yolu yok: `scripts/run_session.py:740`
  `synthetic = bool(args.sim)`; `session.json` `mode: "robot"`, dosyalarda `SYNTHETIC_` öneki
  yok. Bu provada veriler `logs/fakerobot_SYNTHETIC_*/data/P906/` altına yazıldı ve her klasöre
  `SYNTHETIC_README.txt` kondu; `data/` altına hiçbir şey yazılmadı. Gerçek kuru koşuda test
  kimliği gerçek veriyle karışabilir.
- `robot_session.sh check` yapılandırmayı launch `set:=` olmadan gösterir ("v_robot 0.80,
  audio log/default"); çalışan denetleyicinin ayarı değildir.
- Yer tutucu ses dosyalarıyla her robot yürüyüşü `valid_auto: false` ("placeholder stimulus
  played on a real-audio run"); blok sonunda hepsi için tekrar sorulur.
- 0,5 s'lik bulut kesintisi (`faults2`) yürüyüşü `person_stale` ile bitirir (eşik 0,3 s =
  3 tarama); 0,5 s'lik `/odom` kesintisi `pose_lost` ile (eşik 0,25 s).

## 4. Güvenlik katmanının tepkileri (0,55 m/s, aksi yazılmadıkça)

| Enjekte edilen durum | Olay | Olaya kadar | Robot durana kadar (arızadan) |
|---|---|---|---|
| Nokta bulutu kesildi | `safety_stop(person_stale)` | 0,25–0,30 s | 0,86–0,92 s, 0,36–0,39 m |
| `/odom` kesildi | `safety_stop(pose_lost)` | 0,25 s | 0,88 s, 0,36 m |
| Kişi görünmez oldu | `safety_stop(person_stale)` | 0,30 s | 0,92 s, 0,39 m |
| Tracker öldürüldü | `safety_stop(person_stale)` | 0,25 s | 0,86 s, 0,36 m |
| Denetleyici öldürüldü | olay yok (watchdog) | – | 1,18 s, 0,58 m |
| Joystick L1 | `abort(joystick)` | 0,05 s | 0,58 s, 0,15 m |
| Runner'da `a` tuşu (tty yok, satır kipi) | `abort(operator)` | – | 0,62 s, 0,22 m |
| Sağ teker 1 s durdu (yaklaşma) | `safety_stop(person_stale)` | 0,50 s | 1,10 s, 58,7° dönme |
| Sağ teker 0,5 s durdu (0,80 m/s, şeritte) | `safety_stop(wall_margin)` | 0,19 s | 0,98 s, duvar −0,16 m |
| Kişi tetikten önce durdu (0,80 m/s, P) | `safety_stop(protected_zone)` | – | kenar −0,01 m (Bulgu 7) |
| Kişi tetikten sonra durdu (0,80 m/s, A) | `safety_stop(protected_zone)` | – | kenar 0,21 m |
| Kişi robotun şeridine girdi (0,80 m/s, 2 yürüyüş) | `safety_stop(protected_zone)` | – | kenar 0,37 / 0,42 m |

0,55 m/s'deki "kişi durdu / şeride girdi" denemeleri (`faults`, `faults2`) sol geçişlerde
önce `wall_margin` ile bittiği için (Bulgu 3) bu durumları sınamadı; yukarıdaki satırlar
0,80 m/s'den (`faults3`).

## 5. Robot yolunun gerçek robottan beklediği arayüzler

| Ne | Konu / değer | Tip | Kim yayımlar (robotta) | Kodda |
|---|---|---|---|---|
| Nokta bulutu | `/rslidar_points` (`tracking.cloud_topic`), çerçeve `rslidar`, ~10 Hz | `sensor_msgs/PointCloud2` (x, y, z alanları adla bulunur) | rslidar sürücüsü (`~/mrun.sh lidar`) | `lidar_person_tracker.py:123`, `:168-176` |
| Odometri | `/odom` (`robot_pose.odom_topic`), ~27 Hz | `nav_msgs/Odometry` | `inverse_kinematics_node` | `pass_controller.py:225`, `:304` |
| Joystick | `/joy` (`safety.joystick_topic`); `buttons[4]` veya `[0..3]` → ABORT | `sensor_msgs/Joy` | F710 `joy_node` | `pass_controller.py:220`, `:283` |
| Hız komutu | `/cmd_vel` (yalnızca yürüyüş sırasında + 0,5 s sıfır) | `geometry_msgs/Twist` | tüketen: `kinematics_node` → Roboteq | `pass_controller.py:212` |
| Kişi | `/person_pose`, çerçeve `base_link`, damga = bulut damgası | `geometry_msgs/PointStamped` | tracker | `lidar_person_tracker.py:204-208`, `pass_controller.py:289`, `:376` |
| Duvar pozu | `/hri/wall_pose` (JSON) | `std_msgs/String` | tracker | `lidar_person_tracker.py:212`, `pass_controller.py:316` |
| Ses | `aplay -q -D <audio.aplay_device>`; `default` ise runner başlamaz | – | USB hoparlör | `pass_controller.py:140`, `audio.py:202` |

- Bulutun `frame_id`'si **kullanılmıyor**, TF yok: dönüşüm yalnızca `tracking.lidar_*`'den gelir.
  Üç bulut düzeni denendi (16, 26 ve 32 baytlık nokta adımı); hepsi çözülüyor.
- Zaman: `use_sim_time` yok, duvar saati. Bulut damgası ROS saatinden 0,05 s'den fazla ilerideyse
  veya 1,0 s'den eskiyse sistem çalışmaz (Bulgu 5).
- Launch parametreleri: tracker `config`, `set`, `cloud_topic` (isteğe bağlı), `scan_topic` (""),
  `frame_id` (`base_link`); denetleyici `config`, `set`, `sim` (okunmuyor), `person_source`,
  `robot_pose_source` (`odom`), `audio_mode` (`aplay`), `audio_device`.
- `move_base` da `/cmd_vel` yayımlar; çalışmamalı. `joy_to_vel_node` yalnızca L1 basılıyken
  yayımlar.

## 6. Provayı tekrarlama

Depo kökünden, ana makinede. Hiçbir şey indirilmez; izlenen dosyalar değişmez.

```bash
# ROS'suz öz denetim (sahte LiDAR doğrudan tracker'a)
python3 docker/fakerobot/selfcheck.py

# tek senaryo (başka moborobo-hri:noetic kapsayıcısı bitene kadar 30 dk bekler)
docker/fakerobot/run.sh smoke
docker/fakerobot/run.sh base055w

# birkaç senaryo, 3'er paralel
docker/fakerobot/batch.sh -j 3 base055w base055 base080 base080w human055 long055 \
    faults faults2 faults3 kill_controller kill_tracker clock_behind clock_ahead \
    mount mountyaw bystander shipped lag03 lag04 seam180

# çözümleme (ROS'suz)
python3 docker/fakerobot/analyze.py logs/fakerobot_SYNTHETIC_base055w
python3 docker/fakerobot/fault_times.py logs/fakerobot_SYNTHETIC_faults logs/fakerobot_SYNTHETIC_faults3
```

- Senaryo = `docker/fakerobot/scenarios/<ad>.yaml` (`walks`, `set`, `fake:` altında
  `fake_robot.py` parametreleri ve `faults`).
- Aynı adlı çıktı klasörü varsa senaryo çalışmaz: `logs/fakerobot_SYNTHETIC_<ad>/` önce
  silinmeli veya senaryo yeni adla kopyalanmalı.
- Kapsayıcı içinde çalışan sıra (`in_fakerobot.sh`): `roscore -p 11411` → `fake_robot.py` →
  `fake_rec.py` → `scripts/robot_session.sh check` →
  `scripts/robot_session.sh launch audio_device:=null set:="…"` →
  `drive_session.py … scripts/robot_session.sh session 906 --data-dir … --allow-placeholder --set …`.
- Robotta aynı prova: `fake_robot.py` Orin kapsayıcısında
  `ROS_MASTER_URI=http://localhost:11411 MOBOROBOT_KEEP_ROS_ENV=1` ile, motorlar kapalı
  çalıştırılabilir (Python 3.8 / numpy 1.17 ile uyumlu yazıldı; orada denenmedi).

## 7. Sahte dünyanın sınırları ve doğrulanamayanlar

- Sürüş modeli (gecikme, teker ölçekleme, 0,40 m iz genişliği, watchdog) varsayımdır; gerçek
  gecikme, ivme ve fren ölçülmedi.
- Gerçek rslidar sürücüsünün bulut düzeni, damga kuralı, tur dikişinin yönü ve kör bölgesi
  bilinmiyor; LiDAR'ın robottaki yeri ve yönü ölçülmedi.
- Kişi: silindir veya kaba gövde; kol, çanta, giysi, gerçek yürüyüş yok. Resme bakarak yürüme
  hızı ölçülmedi (0,35 ve 0,5 m/s varsayıldı).
- Koridor: düz, pürüzsüz iki duvar; kapı girintisi, cam, yansıma yok. Zemin eğimi, teker
  kayması, çarpışma fiziği yok.
- Ses yalnızca `null` aygıtta; USB hoparlör, ses gecikmesi ve "Device busy" durumu sınanmadı.
- Jetson Orin'deki işlem süresi, ağ ve Wi-Fi gecikmesi sınanmadı.
- Wizard-of-Oz kipi (`trigger.mode=manual`, `person_source:=none`) ve `tracker:=false`
  çalıştırılmadı. `--resume` ve blok arası tekrar yürüyüşleri çalıştırılmadı.
- `smoke` çıktısı sahte odometri 24,4 Hz iken alındı (sonra ~27–28 Hz'e düzeltildi); diğer
  senaryolar düzeltilmiş sürümle koştu.
- Prova sırasında başka ajanların kapsayıcıları da çalışıyordu (ilk parti başlarken bir tane);
  zamanlama sayıları yüklü bir ana makineden.

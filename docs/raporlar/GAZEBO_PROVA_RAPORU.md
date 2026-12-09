# Gazebo prova raporu — P901 (TODO.md "Gazebo (Linux PC)" maddesi)

Tarih: 2026-12-09 · Branch `feat/real-robot-experiment` (commit `4f94f1ec`, `git_dirty: false`) · Docker imajı `moborobo-hri:noetic`, headless, RTF 0.98–0.99.

**Buradaki her sayı SYNTHETIC'tir** (Gazebo + simüle kişi + placeholder ses). Deney sonucu değildir; yalnızca kodun Gazebo'da nasıl davrandığını gösterir.

## Özet

- **Tam prova çalıştı:** `demo_synthetic.sh gazebo` 30 yürüyüşü ve analizi çıkış kodu 0 ile bitirdi (oturum 7 dk 27 s).
- **T4 kabul ölçütleri (tetikleme, yol yayılımı, ayna simetrisi) geçti**, ama spec'teki 0.9 m/s yürüyen aktörle değil, demo parametreleri ve işbirlikçi simüle kişiyle. 0.9 m/s aktörle bu koridorda hiç tetikleme olmuyor.
- **Gerçek robottan önce düzeltilmesi gereken bir hata bulundu:** robot `stop_x` önünde sıfıra inmeyen çok küçük bir hız komutunda takılıyor, yürüyüş bitmiyor. 59 geçişin 2'si bu yüzden `timeout` oldu; çoğunda bitiş saniyelerce gecikti.
- **Güvenlik katmanı her senaryoda durdurdu:** `protected_zone`, `pose_unverified`, `wall_margin`, `max_person_x` ve duran kişi freni Gazebo'da gözlendi.
- **Gerçek robot zinciri (odometri + LiDAR duvar fit'i + LiDAR kişi takibi) Gazebo'da ancak sim lidarının kör bölge hatası süzülünce geçiş tamamlıyor.** Süzülmeden 10/10 geçiş `pose_unverified` ile duruyor; bu bir simülatör artefaktı, ama gerçek RS-16 için aynı geometri kuru provada kontrol edilmeli.
- Depodaki izlenen hiçbir dosyaya dokunmadım (`git status` yalnızca izlenmeyen dosyalar gösteriyor). Ekler `docker/p901/` altında.

| Madde | Sonuç |
|---|---|
| 1. Tam prova (30 yürüyüş + analiz) | Çalıştı; 1 yürüyüş hata yüzünden `timeout` |
| 2. T4 kabul | Geçti (spec'ten sapmalarla, aşağıda) |
| 3. `step_into_path` güvenlik | Geçti: 10/10 durdu, temas yok |
| 4. `--shipped` → her yürüyüş `no_trigger` | Doğrulandı: 8/8 |
| 5. FINAL-FIX gözlemleri | Dördü de gözlendi |

## 1. Tam prova

```bash
SIM_NAME=p901_demo docker/sim.sh bash scripts/demo_synthetic.sh gazebo --participant 901 --force
```

Veri `data/SYNTHETIC_P901`, analiz `results/SYNTHETIC_demo_gazebo_P901/`, launch logu `logs/demo_gazebo_20261209_102635.log` (ERROR / Traceback / CONFIG MISMATCH yok).

Karşılaştırma için aynı parametre ve tohumlarla offline demoyu da koştum:

```bash
bash scripts/demo_synthetic.sh offline --participant 901 \
  -d results/SYNTHETIC_demo_gazebo_P901/extra/offline -o results/SYNTHETIC_demo_gazebo_P901/extra/offline_out
```

| | Gazebo | Offline (bu branch, bugün) |
|---|---|---|
| completed | 16 | 17 |
| safety_stop (hepsi `protected_zone`) | 7 | 7 |
| timeout | 1 | 0 |
| no_trigger / incomplete / abort | 0 | 0 |
| catch_done | 6/6 | 6/6 |
| B1 hesaplanabilen robot yürüyüşü | 17/24 | 23/24 |
| Mesaja göre completed (P / I / A) | 2 / 7 / 7 | 2 / 7 / 8 |

Görev metnindeki offline beklenti (completed 15, safety_stop 9, B1 17/24) bugünkü offline koşuyla tutmuyor; bugün 17 / 7 / 23 çıktı.

Gazebo'nun değiştirdiği üç şey:

- **Sonuçlar yürüyüş bazında aynı, tek fark `P901_B2_T03`.** Offline'da `completed`, Gazebo'da `timeout`. Geçiş tamamlandı (`pass_complete` 12.0 s), ama robot x = 6.7918'de 0.000228 m/s komutta takıldı ve 40 s sınırına kadar bitmedi. Kök neden aşağıda, hata 1.
- **B1 sayısı 23'ten 17'ye düşüyor, fizik yüzünden değil.** Gazebo provasında kamera izi yok; analiz robotun trial CSV'sindeki kişi konumuna düşüyor (`person source: robot 30, fallbacks from camera: 30`). Bu iz güvenlik duruşundan 0.85 s sonra bitiyor, B1 penceresi dolmuyor (`track_ends_before_window_safety_stop` 6).
- **Sayısal farklar küçük.** B4 en küçük açıklık yürüyüş başına 0.5–8 cm oynuyor. Tetikleme aralığı 2.459–2.499 m (nominal 2.5).

Tamamlanan geçişlerde iki tasarım gözlemi:

- `return_complete` 16/16 geçişte `false`: robot şeride dönmeden `stop_x`'te duruyor, `valid_auto` yine true.
- 17 geçişin 7'sinde `pass_complete` kişi hedef çizgisinde durduktan sonra geliyor (person_x = 5.00, robot_x 6.1). Yani "tamamlanan" geçişlerin bir kısmı duran kişinin geçilmesi.

Süre: yürüyüş başına yaklaşık 15 s (30 yürüyüşlük T4 oturumunda istemci 456 s).

## 2. T4 kabul ölçütleri

Tanım (`docs/IMPLEMENTATION_TASKS.md:94`): varsayılan koridor ve 0.9 m/s yürüyen aktörle, mesaj taraf başına 10/10 koşuda `trigger_gap` ±15 cm içinde; robot yolunun yanal yayılımı < 5 cm; güvenlik duruşu yok; sol/sağ yollar ayna görüntüsü.

**Spec birebir koşulamıyor.** 0.9 m/s aktörle (`--human walking --human-speed 0.9`, robot 1.2 m/s) 4/4 robot yürüyüşü `no_trigger` verdi (`person past trigger.max_person_x 4.40`); kişi hedefe varana kadar aralık 3.3 m'nin altına inmedi. Veri: `extra/actor`.

Bu yüzden ölçütleri demo parametreleriyle ve her mesajda 0.35 m kenara çekilen simüle kişiyle ölçtüm (1.75 m koridorda yerinde kalan kişi her geçişi `protected_zone` ile durduruyor):

```bash
docker/sim.sh python3 scripts/make_corridor.py --from-config --human kinematic --set robot.v_robot=1.2 \
  --set robot.v_robot_limit=1.2 --set trigger.shift_start=trigger --set trigger.trigger_gap=2.5 \
  --set person_sim.v_h=0.5 --out worlds/p901_demo.world
X=results/SYNTHETIC_demo_gazebo_P901/extra
docker/sim.sh bash -c "python3 scripts/make_schedule.py 901 --synthetic --out $X/t4/SYNTHETIC_P901 && \
  docker/in_sim.sh --launch 'p901_demo_from_config.launch gui:=false' --log logs/p901_t4.log -- \
  python3 scripts/run_session.py 901 --sim --human kinematic --data-dir $X/t4 \
  --set person_sim.p_wrong_side=0 --set person_sim.p_slow_down=0 --set person_sim.response.P.direction=away \
  --set person_sim.response.P.mean=0.35 --set person_sim.response.I.mean=0.35"
python3 docker/p901/analyze.py $X/t4/SYNTHETIC_P901 --gap 2.5
```

| Ölçüt | T4 koşusu (24 robot yürüyüşü) | Ana demo | Karar |
|---|---|---|---|
| Tetikleme ±15 cm, sol | 12/12, hata −0.037 … −0.001 m | 12/12, −0.034 … −0.001 | Geçti |
| Tetikleme ±15 cm, sağ | 12/12, hata −0.036 … −0.002 m | 12/12, −0.041 … −0.001 | Geçti |
| Yol yayılımı < 5 cm, sol | 0.0026 m (12 geçiş) | 0.0018 m (8) | Geçti |
| Yol yayılımı < 5 cm, sağ | 0.0016 m (12 geçiş) | 0.0020 m (8) | Geçti |
| Ayna simetrisi | en büyük \|y_sol + y_sağ\| 0.0018 m | 0.0018 m | Geçti |
| Güvenlik duruşu yok | 24/24 completed | 7 duruş | T4 koşusunda geçti |

Ölçüm notları:

- Yayılım, yollar tetikleme noktasına hizalanarak (x − x_tetik) ve en erken `pass_complete`'e kadar ölçüldü. Mutlak x'te yayılım 0.21–0.44 m; bunun nedeni tetikleme ve dönüş noktasının kişinin hızına bağlı olması, sürücü değil.
- Sürücünün referanstan sapması en çok 0.012 m; en yüksek hız 1.203 m/s; robot merkezi 6.800 m'yi geçmedi.
- Geçişte robot–duvar açıklığı en az 0.122 m (FINAL-FIX model tahmini 0.078–0.106 m).
- Tetikleme hatası hep negatif (20 Hz adımda yaklaşık 3.5 cm'lik geç tetikleme).

## 3. Güvenlik katmanı: `step_into_path`

```bash
docker/sim.sh bash -c "python3 scripts/make_schedule.py 901 --synthetic --out $X/step/SYNTHETIC_P901 && \
  docker/in_sim.sh --launch 'p901_demo_from_config.launch gui:=false person_mode:=step_into_path step_at_x:=3.0' \
  --log logs/p901_step.log -- python3 docker/run_walks.py 12 901 --sim --human kinematic --data-dir $X/step"
```

- **Robot 10/10 robot yürüyüşünde durdu.** Olay `safety_stop {"reason":"protected_zone"}`, `trial_end` sonucu `safety_stop`, `valid_auto: false`. `abort` olayı yok.
- **Durma mesafesi 0.494–0.506 m** (1.2 m/s'den, `dec_emergency` 1.5 m/s²; duruştan `trial_end`'e 0.85 s).
- **Olay anında yüzey-yüzey açıklık 0.567–0.777 m, en küçük açıklık 0.146–0.298 m.** Temas yok.
- Ana demodaki 7 `protected_zone` duruşunda durma mesafesi 0.506–0.534 m, en küçük açıklık 0.151–0.596 m.
- Bu modda 2 catch yürüyüşü `timeout` oldu: kişi x ≈ 3'te durduğu için catch hiç bitmiyor. Test modunun yan etkisi.

Fren idealdir: sim sürücüsü komutu 1.5 m/s² ile uyguluyor. Gerçek robotun freni ve gecikmesi ölçülmedi.

## 4. Gönderilen config (`--shipped`)

`demo_synthetic.sh --shipped`'in yaptığının aynısını (override'sız `make_corridor.py --from-config`) ayrı dosya adıyla ve 10 yürüyüşle koştum:

```bash
docker/sim.sh python3 scripts/make_corridor.py --from-config --human kinematic --out worlds/p901_shipped.world
docker/sim.sh bash -c "python3 scripts/make_schedule.py 901 --synthetic --out $X/shipped/SYNTHETIC_P901 && \
  docker/in_sim.sh --launch 'p901_shipped_from_config.launch gui:=false' --log logs/p901_shipped.log -- \
  python3 docker/run_walks.py 10 901 --sim --human kinematic --data-dir $X/shipped"
```

README'nin dediği doğru: **8/8 robot yürüyüşü `no_trigger`**, 2/2 catch `catch_done`. Hepsinde neden `person past trigger.max_person_x 4.40 before the trigger`. Robot en çok 0.801 m/s'ye çıktı, x ≈ 0.31 m'de durdu, kişiye 2.38 m'den fazla yaklaşmadı.

## 5. FINAL-FIX değişiklikleri

| Değişiklik | Nasıl tetiklendi | Gözlenen |
|---|---|---|
| `max_person_x` 4.4 | Shipped config (madde 4) | 8/8: mesaj çalmadı, robot `dec_v` ile durdu, `no_trigger` |
| Duran kişi freni | Shipped config, kişi x = 4.2'de duruyor | 2/2: `person stopped at x 4.20 (>= trigger.stopped_halt_x 4.00)`; kişi durduktan 0.80 s sonra fren, robot x = 0.79'da |
| `pose_unverified` | Odometri + duvar fit'i; ikinci yürüyüşte tracker öldürüldü | Son fit'ten 1.01 s sonra `safety_stop {"reason":"pose_unverified"}`; 0.51 m'de durdu |
| Duvar fit'i yokken ret | Aynı koşu, sonraki robot yürüyüşü | `abort {"reason":"request_invalid", "detail":"no LiDAR wall fix in the last 1.0 s … (last 14.6 s ago)"}` |
| `wall_margin` + geri dönme | Robot seyir hızında duvara doğru ışınlandı | 2/2 `safety_stop {"reason":"wall_margin"}`; frenlerken `cmd_w` yaw'ın tersine (−0.75 … −1.0 rad/s) |
| Gecikme telafili duvar füzyonu | Odometri koşuları | Yürüyüş başına 130–162 fit, en büyük düzeltme 0.7 mm / 0.001 rad |

Komutlar (`docker/p901/` altındaki yardımcılarla):

```bash
# duran kişi
docker/in_sim.sh --launch 'stopped.launch end_x:=4.2' -- python3 docker/run_walks.py 2 901 --sim --human kinematic --data-dir $X/stopped
# pose_unverified
docker/in_sim.sh --launch 'lidar.launch person_from:=truth' --nodes '/pass_controller /person_model /cmd_vel_limiter /lidar_person_tracker' -- \
  docker/p901/with_helpers.sh 'python3 docker/p901/inject.py 2 kill /lidar_person_tracker -1.0' -- \
  python3 docker/run_walks.py 4 901 --sim --human kinematic --reset world --data-dir $X/odom_kill
# wall_margin
docker/in_sim.sh --launch 'p901_demo_from_config.launch gui:=false' -- docker/p901/with_helpers.sh \
  'python3 docker/p901/inject.py 1 teleport 0.52 0.25 -0.6' 'python3 docker/p901/inject.py 2 teleport -0.55 -0.10 -0.6' -- \
  python3 docker/run_walks.py 2 901 --sim --human kinematic --data-dir $X/wall
```

`wall_margin` ayrıntısı:

- **Yürüyüş 1** (y = 0.52, yaw = +0.25 rad, 1.19 m/s): duruş bir sonraki adımda geldi (açıklık 0.038 m), ama robot duvara çarptı (hız 50 ms'de 1.10'dan 0.41 m/s'ye düştü, açıklık 0.009 m). 14° sapma ve 1.2 m/s'de 4 cm'lik eşik teması önlemeye yetmiyor.
- **Yürüyüş 2** (y = −0.55, yaw = −0.10 rad): sürücü önce kendisi düzeltti; arka köşe dışarı savrulunca açıklık 0.035 m'ye indi ve duruş geldi. En küçük açıklık 0.032 m, temas yok, bitişte 0.177 m.

### Gerçek robot zinciri Gazebo'da

Launch dosyası bunu desteklemiyor; `docker/p901/lidar.launch` ile kurdum: `pass_controller` odometri pozuyla, `lidar_person_tracker.py` sim'in 2B `/scan`'i üzerinde.

| Koşu | Robot yürüyüşleri | Sonuç |
|---|---|---|
| Odometri + duvar fit'i, kişi sim'den (`extra/odom_truth`) | 10 | 10/10 `pose_unverified` |
| Aynısı, kör bölge süzgeciyle (`extra/odom_truth_blind`) | 10 | 9 completed, 1 `timeout` (hata 1) |
| Kişi de LiDAR tracker'dan, süzgeçle (`extra/lidar_blind_wall`) | 8 | 8/8 completed |

- **Süzgeçsiz 10/10 duruşun nedeni simülatör.** Robot geçiş şeridindeyken (|y| ≥ 0.44) yakın duvar 0.395 m'de, sim lidarının `range_min` değeri 0.45 m (`description/laser2d.xacro:39`). Gazebo ışını `range_min`'den başlatıyor, duvarın iç yüzünü görmeyip arka yüzünü 0.10 m uzakta döndürüyor (kaydedilen taramada y = 0.47–0.51, beklenen 0.395). Fit kalitesi 0.14–0.17'ye düşüyor (eşik 0.5), fit 1.9–2.0 s kesiliyor.
- **Duruş kişinin tam yanında oluyor** (açıklık 0.28–0.53 m). Gerçek robotta fit geçiş şeridinde bozulursa aynı şey olur.
- **Süzgeçle zincir çalışıyor.** `docker/p901/scan_blind.py` bu ışınları siliyor. Sonra duvar fit'i kesintisiz (en uzun aralık 0.2 s), fit hatası ≤ 5 mm / 0.004 rad.
- **Tracker doğruluğu (kişi LiDAR'dan, 1874 ölçüm):** konum hatası en çok 0.017 m (x) ve 0.027 m (y); hareket sırasında `person_age` ortalama 0.064 s, en çok 0.119 s (sınır 0.3 s). Tetikleme 8/8 ±15 cm içinde (−0.049 … −0.014 m).

Bu, 2B düzlemsel taramayla ve ideal silindir kişiyle ölçüldü; RS-16 nokta bulutu yolu koşmadı.

## Bulunan hatalar

**1. Robot `stop_x` önünde sıfıra inmeyen komutta takılıyor; yürüyüş bitmiyor.**

- Gözlem: fren sonunda `cmd_v` 0.05'ten 0.00023 m/s'ye düşüp orada kalıyor (`SYNTHETIC_trial_13.csv`, 13.75 s'den 41 s'ye). Ana demoda 17 geçişin 13'ünde, T4 koşusunda 24'ün 15'inde bu durum 1 s'den uzun sürdü (en çok 7.5 s). İki yürüyüşte 40 s sınırına dayandı ve tamamlanmış geçiş `timeout`, `valid_auto: false` olarak kaydedildi (`data/SYNTHETIC_P901` B2_T03; `extra/odom_truth_blind` B1_T08).
- Kök neden, `src/hearing_pass/trial_logic.py`:
  - `:1152` fren öngörüsü `x_pred = x + v_eff * brake_lookahead_s + extra` ölçülen hızı kullanıyor. Robot henüz 0.05 m/s ile giderken `x_pred` `stop_x`'e değiyor ve `:1158` `v_cap` sıfıra çok yakın ama pozitif çıkıyor.
  - `:1321` STOP durumunda hedef `min(v_cruise, v_cmd)`: komut bir daha artamıyor. Robot durunca `x_pred` geri çekiliyor, sınır yükseliyor, ama komut 0.0002'de kalıyor.
  - `:1128` `_at_rest` yalnızca `v_cmd > 0.0` değilken dinlenme sayıyor. Komut hiç tam sıfır olmuyor.
  - FINAL-FIX 7 ile `~brake_lookahead_s` varsayılanı 0'dan `robot.actuation_lag_s` 0.2 s'ye çıktı (`scripts/pass_controller.py:185`); offline demo ideal robot kullandığı için bunu göstermiyor.
- Gerçek robotta 0.0002 m/s motor ölü bandının altında kalır: robot hiç ilerlemez, takılma kendiliğinden çözülmez. Tamamlanan geçişlerin çoğu `timeout` olabilir.

**2. `run_session.py` terminalsiz koşunca bir çekirdeği tüketiyor.** `scripts/run_session.py:172-181`: stdin TTY değilse ve EOF'taysa `select` hemen dönüyor, `readline()` boş dönüyor, `["\n"]` üretiliyor; `wait_trial` döngüsü uykusuz dönüyor. Ölçülen: %88–92 CPU. TTY'li robot oturumunu etkilemez.

**3. Oturum sonunda `ValueError: I/O operation on closed file`.** `scripts/run_session.py:236` → `src/hearing_pass/session.py:744`: olay dosyası kapandıktan sonra gelen bir `/hri/events` mesajı loglanmaya çalışılıyor. Veri kaybı görmedim (30 `trial_end`, durum `completed`).

**4. Tracker ve denetleyici sim saatinin geri gitmesini beklemiyor (yalnızca sim).** `scripts/lidar_person_tracker.py:161`: `reset_simulation` sonrası `stamp - last_proc_stamp` negatif, tracker eski zamana ulaşana kadar tarama işlemiyor. `scripts/pass_controller.py:326`: `last_wall_stamp` yalnızca büyüyor. LiDAR'lı sim provası bu yüzden `--reset world` ister.

**5. `--reset world` ile simüle kişi başlangıca dönmüyor (yalnızca sim).** `scripts/person_model.py` kişiyi yalnızca saat geri gidince sıfırlıyor. Kişi hedefte kalınca LiDAR'lı zincirde sonraki robot yürüyüşü `start placement check: no fresh person estimate` ile reddediliyor (ilk denemede 9/10 ret). LiDAR'lı koşuları yürüyüş başına taze launch ile yaptım (`docker/p901/lidar_loop.sh`).

**6. Sim lidarı kör bölgede hayalet duvar döndürüyor.** `description/laser2d.xacro:39`, yukarıda anlatıldı.

Yük altında iki kez `/person_pose stamped 0.05–0.07 s in the future: dropped` görüldü (`logs/p901_t4.log`, dört sim aynı anda koşarken); tek ölçüm düştü, etkisi olmadı.

## Gerçek robota çıkmadan önce, öncelik sırasıyla

1. **Hata 1'i düzelt** (STOP'ta küçük komutu sıfır say ya da `_at_rest`'i ölçülen hız ve eşikle tanımla) ve gecikmeli robot modeliyle bir test ekle. Düzeltilmeden her oturumda geçerli geçişler `timeout` olarak kaybolabilir.
2. **Kuru provada robotu geçiş şeridine (y = ±0.5) koyup tracker'ın `wall … q=` değerine bak.** Yakın duvar sensörden 0.375 m'de; RS-16'nın kör bölgesini veri sayfasından doğrula. q 0.5'in altına 1 s düşerse her geçiş kişinin yanında `pose_unverified` ile durur.
3. **Aynı provada yandaki kişinin izini kontrol et.** Ortada kalan kişinin yüzeyi sensöre yaklaşık 0.23 m; kör bölgedeyse iz 0.3 s'de bayatlar ve `person_stale` duruşu gelir. Sim'de kör bölgeyi 0.58 m alınca tam bu oldu (`extra/lidar_blind`, 2/2).
4. **Freni ve sürüş gecikmesini ölç** (`robot.dec_emergency`, `robot.actuation_lag_s`). Buradaki 0.49–0.53 m durma mesafesi ve 0.146 m en küçük açıklık ideal frene ait.
5. **`wall_margin` eşiğine güvenme.** 14° sapmada teması önlemedi; sağ teker arızası giderilmeden katılımcıyla koşma (TODO'da zaten var).
6. **Uygulanabilirlik kararı** (protokol §3.6) hâlâ açık: shipped config'le 8/8 `no_trigger`; demo parametreleriyle bile geçişlerin yaklaşık yarısı kişi hedefte durduktan sonra tamamlanıyor ve şeride dönüş hiç bitmiyor.
7. Hata 2 ve 3 kozmetik; 4–6 yalnızca sim provasını etkiliyor.

## Kullanıcının üç maddesi (hoparlör, yol izleme, dış takip)

- **Otonom yol izleme kodda var ve Gazebo'da çalıştı.** `pass_controller.py` sabit yolu geçiş hızında tekrar tekrar izliyor: 24/24 geçiş, referanstan sapma ≤ 1.2 cm, koşular arası yayılım ≤ 0.5 cm. gmapping / move_base kullanılmıyor.
- **Takip sensörü kodda tanımlı.** Robot üstünde RS-16 → `lidar_person_tracker.py` → `/person_pose`; analiz için ayrıca telefon kamerası (`tracking/`). Tracker Gazebo'da 2B taramayla ≤ 2.7 cm hatayla çalıştı. Kamera hattı ve RS-16 nokta bulutu yolu koşmadı.
- **Hoparlörün kod yolu var, sınanmadı.** `audio.py` `aplay` ile sabit ALSA cihazına çalıyor ve başlangıcı damgalıyor; sim'de ses yalnızca `log` olayı. Gecikme ölçümü kodda yok: `docs/reference/T4.md` not 19'a göre ALSA gecikmesi damgaya dahil değil ve sync chime ile bir kez ölçülmesi gerekiyor.

## Koşturulamayanlar

- Spec'teki T4 kabulü (0.9 m/s aktör, güvenlik duruşsuz, tamamlanan geçiş): bu koridor ve config'le tetikleme olmuyor.
- `aplay` ile gerçek ses ve gecikme ölçümü (konteynerde ses aygıtı yok).
- RS-16 3B nokta bulutu yolu (`lidar:=rs16` gpu_ray ister; headless konteynerde denemedim).
- `tracking/` kamera hattı (imajda opencv / mediapipe yok).
- GUI'li koşu, joystick abort, manuel (Wizard-of-Oz) tetikleme.
- `person_stale` / `person_lost` nedenlerini ayrıca tetiklemedim; `person_stale` yalnızca yukarıdaki kör bölge koşusunda yan ürün olarak görüldü.

## Dosyalar

- Rapor: `/home/berke/hearing-the-pass-sim/results/GAZEBO_PROVA_RAPORU.md`
- Ana oturum: `/home/berke/hearing-the-pass-sim/data/SYNTHETIC_P901/`
- Analiz ve ek koşular: `/home/berke/hearing-the-pass-sim/results/SYNTHETIC_demo_gazebo_P901/` (`extra/` altında `t4`, `step`, `shipped`, `stopped`, `wall`, `odom_kill`, `odom_truth`, `odom_truth_blind`, `lidar`, `lidar_blind`, `lidar_blind_wall`, `actor`, `offline`, `offline_out`, `scan_y048.npy`)
- Yardımcılar (git'te izlenmiyor): `/home/berke/hearing-the-pass-sim/docker/p901/` — `lidar.launch`, `stopped.launch`, `inject.py`, `rec.py`, `scan_blind.py`, `scan_probe.py`, `with_helpers.sh`, `lidar_loop.sh`, `analyze.py`, `rec_an.py`
- Üretilen dünyalar: `worlds/experiment.*` (demo script'inin varsayılanı), `worlds/p901_demo.*`, `worlds/p901_shipped.*`, `worlds/p901_actor.*`
- Loglar: `logs/demo_gazebo_20261209_102635.log`, `logs/p901_*.log`

Arkada konteyner bırakmadım (`docker ps -a` içinde `p901_*` yok).

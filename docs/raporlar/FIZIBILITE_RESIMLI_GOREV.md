# Resimli yürüyüş görevi için yapılabilirlik haritası ve öneri (MODEL TAHMİNİ)

> **MODEL TAHMİNİ / SENTETİK. Çalışma verisi değildir.** Tüm sayılar `scripts/controller_sweep.py`
> (robottaki `PassStateMachine` + ideal robot + SIM-ONLY kişi modeli) ve
> `scripts/feasibility_sweep.py` (kinematik model) çıktılarıdır. Yerleştirici (placeholder)
> uyaran süreleri kullanıldı. Resimli görevle yürüme hızı **henüz ölçülmedi**. Tarih: 2026-12-09.

## 1. Tablo: I ve A için `C` veren yürüme hızları (m/s)

`C` = geçiş tamamlandı ve kişi t0 + 1.5 s anında hâlâ yürüyor (B1 5 m bölüm içinde ölçülebilir).
"≤ x" = en düşük denenen hız 0.10 m/s'den x'e kadar her hız `C`. Çözünürlük 0.01 m/s.

| v_robot | message_end, gap 2.0 (sevk edilen) | message_end, 2.5 | trigger, 2.0 | **A** trigger, 2.5 | **B** = A + robot 25 cm yakın | **C** = B + bölüm 5.5 m | B'de geçiş kişi yürürken biter |
|---|---|---|---|---|---|---|---|
| 0.55 | 0.34–0.36 | 0.15–0.41 | ≤ 0.36 | ≤ 0.41 | ≤ 0.44 | ≤ 0.46 | ≤ 0.26 |
| 0.65 | yok | 0.26–0.46 | ≤ 0.41 | ≤ 0.46 | ≤ 0.50 | ≤ 0.51 | ≤ 0.30 |
| 0.80 | yok | 0.41–0.52 | ≤ 0.46 | ≤ 0.52 | ≤ 0.55 | ≤ 0.58 | ≤ 0.36 |
| 1.00 | yok | yok | 0.38–0.51 | 0.25–0.56 | 0.19–0.59 | 0.19–0.63 | ≤ 0.44 |

A/B/C sütunları shift/return 3.5 s ile; diğerleri sevk edilen 2.5 s ile. `trigger_gap` 3.0 tabloda yok:
3.0 = başlangıç aralığı (robot −2.0, kişi 1.0), mesaj robot kalkarken çalar; sonuç 0.01 m/s'lik
örnekleme ile değişen bir sınır durumudur (ör. 0.55 m/s'de 0.75'te `N`, 0.80'de `C`). Ham:
`raw/ctrl_*gap3.0.md`.

**Sınırın üstünde ne olur:** önce `g` (kişi B1 penceresi bitmeden hedefe varıp durur), sonra `N`
(mesaj yok). **Altında:** 0.55–0.80 m/s robotla 0.10 m/s'e kadar sonuç değişmez; 1.00 m/s robotla
çok yavaş yürüyüşte t0'dan önce güvenlik durması (`s`): A'da 0.25, B/C'de 0.19 m/s'in altında
(P için 0.27'nin altında).

**P ayrı:** tüm `C` hücrelerinde P yürüyüşü `S` (t0'dan sonra güvenlik durması; B1 ölçülebilir,
işaretli). 5 tohumlu sağlamlık koşusunda (B, `p_wrong_side` 0.05, `p_slow_down` 0.10) P 10/10
yürüyüşte 1 `C`, 9 `S`; I/A 20 yürüyüşte 14 `C`, 6 `S` (sınırın altındaki her hızda aynı). Bu,
1.75 m koridorun özelliği: kişi ≥ 0.10 m kenara çekilmezse robot durur.

**Önemli ayrım:** `C` yalnızca B1'in ölçülebildiğini söyler. Geçiş çoğu hücrede kişi hedefte
durduktan **sonra** tamamlanır (son sütun; kinematik model de aynı sınırları verir: 0.65 → 0.30,
0.80 → 0.35–0.40, 1.00 → 0.40–0.45; 0.55 m/s robotla 0.30+ hızda hiçbir geçiş bölüm içinde bitmez).

## 2. Robot hızına göre sınır ve pay (aday B)

| v_robot | en yüksek `C` hızı | yürüme hızı ortalaması için üst değer, SD 0.05 varsayımıyla (ort. + 2 SD ≤ sınır) |
|---|---|---|
| 0.55 | 0.44 | 0.34 |
| 0.65 | 0.50 | 0.40 |
| 0.80 | 0.55 | 0.45 |
| 1.00 (bugünkü 0.80 tavanının üstünde) | 0.59 | 0.49 |

SD 0.05, `person_sim.v_h_sd` varsayımıdır (SIM-ONLY); gerçek kişiler arası/yürüyüşler arası SD
pilotta ölçülmelidir. Aşağı yönde pay pratikte sınırsızdır (1.00 m/s hariç, yukarıya bakın).

## 3. Tek parametre denemeleri (A çevresinde, 2.5 s; 0.55/0.65/0.80/1.00 için en yüksek `C`)

| değişiklik | sonuç |
|---|---|
| temel (trigger, 2.5) | 0.41 / 0.46 / 0.52 / 0.56 |
| `robot.start_x=-1.75` (h0 2.75) | 0.44 / 0.50 / 0.55 / 0.59 |
| `trigger.start_trigger_x=0.75` (h0 2.75) | 0.45 / 0.50 / 0.56 / 0.61 |
| h0 ≤ gap (`start_x` ≥ −1.5 veya `start_trigger_x` ≤ 0.5) | mesaj robot kalkarken çalar: 0.80'e kadar `C`, ama farklı paradigma (aşağı bakın) |
| `robot.acc_v` 1.0 / 2.0 ("hareketli başlama" vekili; ölçülecek değer, seçilemez) | 0.43/0.49/0.56/0.63 ; 0.44/0.50/0.59/0.67 |
| shift/return 2.0 s | 0.55 m/s'de doğrulayıcı reddeder; diğerleri aynı |
| shift/return 3.0 / 3.5 s | sınırlar aynı; 3.5 s'de 1.00 m/s robot yavaş yürüyende `s` |
| `robot.offset` 0.45 | aynı; 0.55 / 0.57: doğrulayıcı reddeder (duvar 0.023 m) |
| `corridor.goal_x=5.5` (+`max_person_x` 4.9) | 0.43 / 0.48 / 0.55 / 0.60 |
| `corridor.goal_x=6.0` (+`max_person_x` 5.4) | kötüleşir: 0.27 / 0.32 / 0.38 / 0.45 (`I`, robot `stop_x` 6.8'e takılır) |
| `safety.front=0.5` | I/A için değişiklik yok |

"Robot zaten hareket ederek başlasın" seçeneği iki betikte de `--set` ile yok; yalnızca `acc_v`
vekili denendi.

## 4. Aday konfigürasyonlar

Hepsine ölçülen hız eklenir: `--set robot.v_robot=<ölçülen> --set robot.v_robot_limit=<ölçülen>`
(simülasyonda ayrıca `--set person_sim.v_h=<ölçülen ort.>`, SIM-ONLY).

- **A (en az değişiklik):**
  `--set trigger.shift_start=trigger --set trigger.trigger_gap=2.5 --set robot.shift_duration=3.5 --set robot.return_duration=3.5`
- **B (önerilen, +0.03–0.04 m/s pay):** A + `--set robot.start_x=-1.75` (zemin bandı: robot başlangıç işareti −1.75)
- **C (en fazla pay):** B + `--set corridor.goal_x=5.5 --set trigger.max_person_x=4.9` (hedef bandı 5.5 m; B1/kamera kalibrasyonu yeni bölüme göre)

**Doğrulayıcı (`make check-config` mantığı, aynı `--set`'lerle, v_robot 0.55–1.00, gecikme 0.1/0.2/0.3 s):**
A, B, C'de 3.5 s ile **tek uyarı** kalır: *"a person on the centre line is 0.000 m from the robot
side … needs the person to move over by >= 0.100 m first"*. Duvar uyarısı yok: izleyici modeliyle
duvar payı 0.087 m (0.55 m/s, gecikme 0.3 s) – 0.132 m. Karşılaştırma: sevk edilen 2.5 s ile
0.80 m/s / 0.2 s'de **0.078 m < 0.080** uyarısı; 0.55 m/s / 0.2 s'de 0.055 m (uyarı); 0.55 ve
0.65 m/s / 0.3 s'de 0.033 / 0.039 m → **reddedilir**. Yani yavaş robotla 2.5 s kullanılmamalı.

**Sahada ölçülecekler (seçim bunlara göre):**
1. **Resimli görevle yürüme hızı**: kişi başı ortalama ve yürüyüşler arası SD (5 m bölümde
   kronometre/kamera, ≥ 5 kişi × birkaç yürüyüş). Karar kuralı: ort. + 2 SD ≤ Bölüm 2 sınırı.
2. **Teker onarımı sonrası robot hızı** (`scripts/measure_robot_speed.py`). 0.80 m/s'e
   ulaşılırsa B ≈ 0.45 m/s ortalamaya kadar; 0.55'te kalırsa ≈ 0.34'e kadar.
3. **Sürüş gecikmesi** `robot.actuation_lag_s`: 0.3 s'e yakınsa 3.5 s şart; ≤ 0.1 s ise 3.0 s yeter.
4. `acc_v` ve gerçek `word_end_s` (yerleştiriciler yerine); sonra iki süpürmeyi ölçülen değerlerle tekrar.

## 5. Hâlâ yapılamayan

- Sevk edilen config (`message_end`, gap 2.0): 0.55 m/s'de yalnızca 0.34–0.36, diğer hızlarda hiç `C` yok.
- **0.60 m/s ve üstü yürüyüş** 0.80 m/s robotla hiçbir adayda `C` vermez; normal yürüyüş (~1.0 m/s) hiçbir kombinasyonda olmaz.
- Geçişin kişi **yürürken** bitmesi yalnızca çok yavaş yürüyüşte (≤ 0.26–0.36 m/s, 0.55–0.80 m/s robot) mümkün; üstünde robot, hedefte duran kişiyi geçer.
- **P**: dar koridorda P yürüyüşlerinin çoğu güvenlik durmasıyla biter (seçici örneklem).
- Mesajı robot kalkarken çaldırmak (h0 ≤ gap) her hızda `C` verir ama mesaj geçişin tamamlanmasından ~8–15 s önce gelir; önerideki 3–5 s öncü süre hedefiyle çelişir ve protokol değişikliği ister.
- Resim görevi önerideki "kısa kodu akılda tutma" görevinin yerine geçecekse bu bir protokol değişikliğidir (öneri, bölüm 5: "Participants retain a short code"); dikkat kontrolü soruları ayrıca tanımlanmalı.

Ham çıktılar ve komutlar: `raw/`, `run_main.sh`, `run_levers.sh`, `run_extra.sh`,
`run_kinematic.sh`, `check_config.py`, `pass_timing.py`, `summarise_ctrl.py`.

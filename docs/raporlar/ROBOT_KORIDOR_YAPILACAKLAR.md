# Robotla koridor denemesi: bulgular ve yapılacaklar (2026-12-09)

Gerçek MOBOROBO, koridor ölçülen boş genişlik 1,68 m (kolon hizasında 1,66 m), operatör konsolu
(`robot_session.sh console`: t düz, l / r o taraftan geç, b bip, h başlangıca dön, x başlangıcı kaydet).

## LiDAR'ın gördüğü koridor

![üstten görünüş](lidar_sag_taraf.png)

- **Sol duvar (tablolu):** 8 m boyunca tek düz çizgi. Konum ölçmek için güvenilir.
- **Sağ taraf:** kolon (1,66 m), sonra pencere bölümü: 0,6–0,8 m yükseklikte pervaz/kalorifer önü
  (boş genişlik 1,79 m), pervazın altına çarpan ışınlardan kavisli izler, 0,3 m'de 1,27 / 1,42 m'de
  arka duvar. Yani sağda 4–5 farklı "duvar" adayı var.

## Neden durdu / döndü

1. **`pose_unverified` durması (r ile geçiş, walk 6):** iki duvarlı fit sağ duvarı bazen kolon,
   bazen pervaz, bazen iz olarak seçti; sağa kayma başlarken kalite 0,45 → 0,31'e düştü, 1 s duvar
   ölçümü yok → güvenlik durması. Robot motor gecikmesi (~0,3 s) yüzünden durduktan sonra ~7° sağa
   dönük kaldı.
2. **Başlangıca dönüş sonrası yürüyüş reddi ("10,6° sola dönük"):** eve dönüş tekerlek odometrisiyle
   yapılıyordu; joystick ve yerinde dönüşlerden sonra odometri açısı ~14° kaymış. Odometri "evdeyim, 0°"
   derken duvar 10–15° gösterdi.

## Yapılanlar (robota yüklendi)

- [x] **Sadece sol duvar** (`tracking.wall_anchor: left`): sağ taraf fite hiç girmiyor; başlangıç
      tahmini tek duvardan (`anchor_wall_guess`). Yakalanan taramalarda iki duvarlı fit q 0,27,
      sol-duvar fit q 0,80.
- [x] **Eve dönüş duvara göre:** `x` ile başlangıç kaydedilirken duvar fiti (y, yaw) de kaydediliyor;
      dönüşte yanal konum ve açı LiDAR'dan, ileri-geri mesafe odometriden. Duvar fiti yoksa odometri.
      Not: `x` yeni kodla bir kez daha basılmalı (eski kayıtta duvar bilgisi yok).
- [x] **Sağdan daha geniş geçiş:** `corridor.right_extra` (sağ duvar W/2'den bu kadar uzakta) ve
      `robot.offset_right` (sağ geçiş ofseti). Robotta: `right_extra=0.10`, `offset 0.45`,
      `offset_right 0.55`, `start_y -0.10` (robot sol duvara göre merkezin 10 cm sağında başlıyor),
      `shift/return_duration 6.0`. İlk başarılı sağ geçiş: walk 12 (x=5,5 m'de pass_complete, durma yok).
      Doğrulama artık her iki tarafın süpürme payını kontrol ediyor.

## Yapılacaklar

- [ ] Yeni kodla: robotu başlangıca koy, **x** (başlangıcı kaydet), sonra t / l / r denemeleri.
      Her denemede durma olursa konsol + kontrolcü sekmesindeki `wall ... q=` satırlarına bak.
- [ ] Sağ geçişte `offset_right` 0,55 yeterince geniş mi? Gerekirse 0,60 (duvar payı modelde hâlâ
      ≥ 0,04 m; gerçek payı ilk denemede gözle kontrol et).
- [ ] Sol geçiş 0,45'te kalıyor (sol duvarda tablolar var); daha geniş istenirse `robot.offset`.
- [ ] LiDAR montaj açısı: düz giderken duvar −2…−3° okunuyor → `tracking.lidar_yaw` kalibrasyonu.
- [ ] Motor gecikmesi ölçümü (`tools/actuation_lag.py`, konum türevli hızla) → `robot.actuation_lag_s`.
- [ ] Bluetooth hoparlör senkron gecikmesi ölçümü.
- [ ] Eve dönüşte arka engel algısı yok: geri giderken arkanın boş olduğundan emin ol.

## Çalışan kontrolcü komutu (2026-12-09 son hali)

```
robot_session.sh launch person_source:=none audio_mode:=remote 'set:=trigger.mode=manual
  trigger.shift_start=trigger corridor.width=1.68 corridor.right_extra=0.10 robot.v_robot=0.6
  robot.offset=0.45 robot.offset_right=0.55 robot.shift_duration=6.0 robot.return_duration=6.0
  robot.actuation_lag_s=0.33 robot.start_y=-0.10'
```

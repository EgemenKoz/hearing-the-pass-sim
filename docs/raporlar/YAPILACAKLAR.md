# Hearing the Pass — gerçek deney öncesi yapılacaklar

Kaynak: `~/hearing-the-pass-sim` (`feat/real-robot-experiment`) içindeki `TODO.md` ve
`docs/EXPERIMENT_PROTOCOL.md` §3.6; 2026-12-09 konuşması. Değerler `config/experiment.yaml`'a yazılır.

## Berke'nin / ekibin yapacakları (donanım ve saha)

- [ ] **Resim göreviyle yürüme hızını ölç.** Robotsuz, 5 m, birkaç kişi, kronometre. Hedef: 0,5 m/s ve altı
      (model tahmini; robot 0,80 m/s ve `trigger.shift_start: trigger`, tetikleme mesafesi 2,5 m ise).
      Resim yan duvarda olmasın (elde ya da tam karşıda, hedefte).
- [ ] **Sağ teker** aralıklı duruyor (2026-12-07). Güç kapalıyken sağ motor faz / hall / sürücü
      konnektörlerine bak. Düzelmeden katılımcıyla koşu yok.
- [ ] **Robot hızı, ivme, fren mesafesi**: `scripts/measure_robot_speed.py` ya da 5 m kronometre →
      `robot.v_robot`, `robot.v_robot_limit`, `acc_v`, `dec_v`. (Şimdiye dek: joystick sınırında ~0,55 m/s.)
- [ ] **Komut gecikmesi** (`/cmd_vel` adımı → teker hızı, bag kaydından) → `robot.actuation_lag_s`
      (yer tutucu 0,2 s); `rostopic hz /odom` da not edilecek.
- [ ] **USB hoparlör** tak, cihaz adını gir → `audio.aplay_device`.
- [ ] **Gerçek mesajları kaydet** (P / I / A, sağ-sol), `word_end_s` ölç (`stimuli/README.md`);
      `python scripts/stimuli_check.py --strict` geçmeli. Şu an yer tutucu bip sesleri var.
- [ ] **LiDAR montaj konumu ve açısı** → `tracking.lidar_*`.
- [ ] **Yer bantları**: robot başlangıcı x = −2, başlangıç, 5 m'de hedef, her 1 m çizgi, her 0,5 m işaret.
      Telefon tripodla hedef ucunda, robotun durma noktasının dışında (ön uç x ≈ 7,15 m).
- [ ] **Kamera takibi**: `pip install mediapipe` (+ ffmpeg), telefon kamerasını bant üzerinde kalibre et
      (`tracking/README.md`). Ek indirme gerektirir; kota nedeniyle ertelendi.
- [ ] Protokol §4'teki isim / roller, `package.xml`'de maintainer ve lisans.

## Ekip kararı gerektirenler

- [ ] **Parametre seçimi** (protokol §3.6): yürüme görevi (resim), robot hızı, `trigger.shift_start`,
      `trigger.trigger_gap`. Ölçülen hızlarla `scripts/controller_sweep.py` yeniden koşulacak.
- [ ] Görev rakam kodundan resme değişecekse protokol ve oturum koşucusu (`run_session.py`) güncellenecek;
      proposal tepsi ve telefon okumayı dışarıda bırakıyordu.

## Claude tarafında (bu laptop)

- [ ] Gazebo'da doğrulama: duman testi → 30 yürüyüşlük prova → kabul ölçütleri → güvenlik katmanı.
- [ ] Linux başlatıcı (`~/moborobot-docs/scripts/moborobo.sh`, `hotspot-linux.sh`) bağımsız denetimi.
- [ ] `deploy_to_orin.ps1` için Linux karşılığı.

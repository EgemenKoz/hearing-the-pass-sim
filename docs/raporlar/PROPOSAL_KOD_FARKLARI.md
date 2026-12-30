# Öneri ↔ Protokol v8 ↔ Kod: farklar (karar listesi)

Tarih: 2026-12-09 · Dal: `feat/real-robot-experiment` (commit `4f94f1e`) · Kaynaklar:
21.10.2026 tarihli proje önerisi (Öneri; kişisel bilgi içerdiği için repoda değil), `docs/EXPERIMENT_PROTOCOL.md` v8 (Protokol),
kod (dosya:satır). Bu belge veri içermez. Aşağıdaki hız/süre sayıları ya basit aritmetik ya da
Protokol §3.4–3.5'teki **MODEL TAHMİNİ** taramalardır; çalışma verisi değildir. "Kod" sütunundaki
her ifade kod okunarak veya ROS'suz bir Python parçacığı çalıştırılarak doğrulandı.

Uyum: ✔ uyumlu · ~ kısmen · ✘ farklı

| # | Konu | Öneri | Protokol v8 | Kod (dosya:satır) | Uyum |
|---|---|---|---|---|---|
| 1 | Tasarım | Denek içi, 3 mesaj × 2 taraf, dengeli | §2: aynı | `schedule.py:10-22`; üretilen program: 24 robot (her hücre 4) + 6 catch = 30 | ✔ |
| 2 | Uyaranlar | Türkçe, tek ses; yön kelimesi **başta** ("Sağınızdan geçiyorum", "Solunuza geçin lütfen") | §1: İngilizce metinler, yön kelimesi **sonda** ("Passing on your right") | `stimuli/manifest.yaml:25` `language: en`; tüm WAV'lar PLACEHOLDER bip | ✘ |
| 3 | Ön uyarı (chime) | Sabit, yönsüz, kısa chime; seviye ve gecikme pilotta dondurulur | §1: her mesajdan önce aynı chime | `manifest.yaml:31` `chime_to_message_s` 0.60 (tasarım değeri, ölçülmedi) | ~ |
| 4 | Robotun yanal hareketi | Yanal hareketin başlangıcı beyan edilmeli; erken kayma ve motor sesi tarafı konuşmadan önce ele verebilir | §2: tetikten sabit gecikme; §3.6 `shift_start: trigger` öneriyor | `trial_logic.py:410-431`: `trigger` → gecikme 0, yani robot **chime anında** yana kayar (yön kelimesinden ~1.2–1.5 s önce) | ✘ (seçilecek ayara bağlı) |
| 5 | Karşılaşma / catch | 24 + 6 sessiz yürüyüş, sözde taraf ataması, 3 blok | §2: aynı; catch blok başında değil, art arda değil | `schedule.py:18-21`: catch yürüyüşleri 6 hücreyi birer kez kapsar (yalnızca kayıt) | ✔ |
| 6 | Görev | Kısa kodu akılda tutarak yürüme; **tepsi ve aktif telefon okuma çekirdek çalışmadan çıkarıldı**; doğru hane/toplam, tutma süresi, cevap süresi | §2, §6: 4–5 haneli kod; §3.6'da tepsi seçenek olarak geri geliyor | `run_session.py:442-445` kod 3 s gösterilir (`code_shown` olayı); `session.py:624` yalnızca doğru/yanlış (y/n); hane sayısı ve cevap süresi kaydı yok; resim görevi için alan yok (`io_formats.py:34-36`) | ✘ (yeni resim planı ile ikinci kez değişiyor) |
| 7 | Geometri | **Engellemeyen geçiş**: kişi düz giderse robot geçebilmeli; dar geçiş "başka bir çalışma"; statik kontrol W ≥ w_h + 2(w_r + c_h + c_w); 1.5 m / 0.8–0.5 m/s örnek | §3.2: 1.75 m × 5 m bölüm; ortadaki kişi ile robot kenarı arası 0.00 m, geçiş için kişi ≥ 0.10 m kaymalı | `config/experiment.yaml:24-28,45`; formül config değerleriyle: 0.55 + 2(0.45 + 0.10 + 0.08) = **1.81 m > 1.75 m** | ✘ |
| 8 | Tetik kuralı | Seviyeye varış süresi τ = g/(v_r − v_h), konuşma başında ~4 s (3–5 s), pozitif kapanma hızı şartı, hedef tutmuyorsa denemeyi "başarısız" kaydet | §3.1: boşluk (gap) 2.0 m kuralı | `trial_logic.py:1330-1334` yalnızca `person_x − robot_x ≤ trigger_gap`; kapanma hızı veya τ kontrolü yok; `max_person_x` 4.4'te durdurma var (`:1303-1309`) | ✘ |
| 9 | Geçiş olabilirliği | Hızlar onaylı değil; geçiş yoksa yavaş yürüyüş, o da olmazsa duran kişi (ayrı soru) | §3.4–3.6: 1.0 m/s yürüyen hiç yakalanmıyor; robot ölçülen ~0.55 m/s, yazılım sınırı 0.80 m/s | Aritmetik: v_r 0.55 veya 0.80 < v_h 1.0 → τ tanımsız (kapanma ≤ 0). MODEL TAHMİNİ (§3.5): sevk edilen ayarla hiç `C` yok; `shift_start=trigger`, gap 2.5 ile v_h ≤ 0.4 (0.55 m/s robot) / ≤ 0.5 (0.80 m/s) | ✘ |
| 10 | İzleme | Kalibre harici izleme, yükseklik düzeltmesi, ortak saat, mikrofonla ölçülmüş ses başlangıcı | §5: tek telefon kamerası, homografi, sync chime; LiDAR yalnız tetik/güvenlik | `tracking/README.md:41-42,116-123` yükseklik düzeltmesi var; `audio.py:9-12` ALSA çıkış gecikmesi **dahil değil** (ölçülmesi gerekiyor) | ~ |
| 11 | Birincil ölçü D(T) | Taban y0 = chime'dan **önceki** ortalama [t_a − 0.75, t_a − 0.25]; referans = yön kelimesinin **başlangıcı** t_w; P için konuşma başlangıcı; T = 1.5 s | §1: B1 = yön kelimesinin **sonundan** 1.5 s sonra | `measures.py:233-242` taban = y(t0) tek örnek; `audio.py:80-87`, `trial_logic.py:999` t0 = mesaj başı + `word_end_s` (kelime **sonu**); P için `word_end_s` = cümle sonu (`manifest.yaml:18-19`). İşaret kuralı aynı (`conventions.py:86-93`) | ✘ |
| 12 | İkincil ölçüler | İlk yön: ≥ 5 cm ve 200 ms süreli; ihlal = insan zarfı robotun süpürülen yoluna + tampon; açıklık = yüzeyden yüzeye; şaşkınlık video kodlaması (2 kodlayıcı, κ); konfor/rahatsızlık/şaşkınlık/nezaket 1–7 | §5, §9, §11: B1–B6, konfor 1–7, her robot geçişinden sonra **taraf sorusu** | B2 eşik 0.10 m, süreklilik yok (`measures.py:245-270`, `experiment.yaml:171`); B3 = kişi merkezinin şerit içine girişi (`measures.py:274-299`); B4 kenar mesafesi ✔ (`:301`); κ hesaplanmıyor (`compute_measures.py:1047`); yürüyüş başına yalnız konfor + taraf (`session.py:627-630`) | ~ |
| 13 | Yanıt penceresi ve başarısızlıklar | t_w + T'den önce güvenlik durması → uç nokta **gözlenmedi**; son konumu taşıma; ön-uyarı uygunluğu, teknik kayıp, müdahale ayrı | §8: t0 sonrası durma "sonuç"tur, B1 analiz edilir | `compute_measures.py:612-619` durma işaretlenir, ölçü hesaplanır; `:836-860` `measurement` politikasında dahil edilir (çalıştırıldı: `safety_stop` + `stop_in_window` → uygun). Hedef çizgisini geçmiş kişi: `:607` yalnızca işaret, `:1416` sayım; dışlama yok | ✘ |
| 14 | Analiz | LMM: katılımcı kesişimi + mesaj eğimleri, taraf, merkezlenmiş ön-uyarı konumu/kayma, robot maruziyet indeksi; yakınsama yedeği; H2 için Holm | §11: ortalama + %95 GA | `compute_measures.py:1148-1166` `b1 ~ message + side + trial_order + (1|participant)`; eğim yok, ön-uyarı kovaryatı yok, `trial_order` = catch dahil `walk_index`; Holm yok; bootstrap GA var (`:943-986`) | ~ |
| 15 | Pilot kapıları | 6–10 kişilik pilot; ses, uyaran, T, eşikler, tetik toleransları dondurulur; N 24/36/48/60 için simülasyonla karşılaştırılır | §11: 6 kişi, ana çalışma hedef 18 (en az 12), N pilot B1 varyansından | `compute_measures.py:95-103` ölçütler (taraf ≥ %90, tetik ±0.2 s/±15 cm, izleme kaybı ≤ %10, oturum ≤ 35 dk, kod %60–95); güç simülasyonu kodu yok | ~ |

Not (#6, yeni plan): Ekip üyesinin "yürürken resme bakma + sonradan resim sorusu" planı Protokol'de
yok. Öneri dikkat dağıtmayı özellikle sözel bellek görevine indirgemiş ve telefon okumayı
çıkarmıştı; resme bakmak görsel bir görevdir ve yürüme hızını düşürmesi bekleniyor, ancak **hızı
ölçülmedi**. Geçişin mümkün olması için (#9) bu görevle yürüyüşün ~0.4–0.5 m/s'ye inmesi gerekir
(MODEL TAHMİNİ).

## (1) Ekibin karar verip kaydetmesi gereken farklar

1. Çalışma "engellemeyen geçiş" olarak mı kalıyor, yoksa 1.75 m koridorda kişinin kaçmasını gerektiren "dar geçiş"e mi dönüşüyor (Öneri bunu ayrı çalışma sayıyor)?
2. Dikkat görevi ne olacak: rakam kodu, resim görevi, ikisi birden, yoksa hiçbiri; ve Öneri'deki "tepsi/telefon yok" gerekçesi nasıl güncellenecek?
3. Resim göreviyle ölçülen yürüme hızı nedir ve geçiş için gereken ≤ 0.4–0.5 m/s'ye iniyor mu (pilot §6 adım 3)?
4. Yürüme hızı inmiyorsa: daha hızlı robot (donanım/güvenlik kararı), farklı geometri, yoksa Öneri'deki "duran kişi" yedeği (yeni başlık/soru) mi?
5. Tetik kuralı: Öneri'deki τ (seviyeye varış süresi, ~4 s) mi, kodda olan boşluk kuralı mı; pozitif kapanma hızı şartı eklenecek mi?
6. `shift_start` hangi değer olacak; `trigger` seçilirse robotun tarafı chime anında belli etmesi nasıl raporlanacak?
7. B1 tabanı: tek örnek y(t0) mı, chime öncesi ortalama mı?
8. B1 referans zamanı: yön kelimesinin sonu mu, başlangıcı mı; P için neye hizalanacak?
9. Uyaranlar Türkçe ve yön kelimesi başta mı olacak (Öneri) yoksa İngilizce/sonda mı (Protokol)?
10. B1 penceresi içinde güvenlik durması olan yürüyüşler: "gözlendi" mi (kod), "gözlenmedi" mi (Öneri), yoksa duyarlılık analizi mi?
11. t0 + 1.5 s'de hedef çizgisini geçmiş kişiler dahil mi, dışarıda mı?
12. Her geçişten sonra sorulan taraf sorusu kalacak mı (Öneri bunu yetersiz ve yanıtı eğitebilir buluyor)?
13. İkincil ölçü eşikleri: ilk yön 10 cm (kod) mu, 5 cm + 200 ms (Öneri) mi; ihlal tanımı şerit merkezi mi, süpürülen zarf mı?
14. Karma model: mesaj eğimleri, ön-uyarı kovaryatları, maruziyet indeksi (catch hariç) eklenecek mi; yakınsama yedeği sırası nedir?
15. Ana çalışma N'i: Protokol'deki 18 (en az 12) mi, Öneri'deki 24–60 bütçe simülasyonu mu?
16. Ses çıkış gecikmesi ve `chime_to_message_s` ne zaman, nasıl ölçülecek?

## (2) Öneri/rapor için önerilen paragraf: simülasyonun rolü

> Gazebo prova ortamı, gerçek robotta çalışan aynı kontrol ve kayıt kodunu deneysiz koşturmak için
> kullanıldı. Bu ortamda şunlar doğrulanabilir: tetikleyicinin hedef boşlukta ve zamanlamada
> ateşlenmesi, robot yolunun tekrarlanabilirliği (yanal yayılım), sol/sağ yolların ayna
> simetrisi, güvenlik katmanının (korunan bölge, duvar payı, eski/kayıp kişi tahmini) doğru
> durumlarda durması, olay ve yörünge kayıtlarının eksiksiz yazılması ve kayıtlardan ölçülere ve
> özet tablolara uzanan analiz hattının uçtan uca çalışması. Simülasyon, insan tepkisiyle ilgili
> hiçbir hipotezi test edemez ve hiçbir etki büyüklüğü vermez: simüle edilen kişinin gecikmesi,
> kayma yönü ve büyüklüğü yapılandırmada elle seçilmiş, açıklayıcı varsayımlardır (`person_sim.*`,
> SIM-ONLY). Bu nedenle simülasyondan elde edilen tüm sayılar MODEL TAHMİNİ veya SENTETİK olarak
> etiketlenmiştir ve çalışma verisi olarak sunulmaz. Simülasyondaki geçiş olabilirliği sonuçları
> da gerçek robot hızı, ivmesi ve gecikmesi ölçülüp yeniden koşturulana kadar ön tahmindir.

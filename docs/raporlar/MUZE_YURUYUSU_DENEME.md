# Müze yürüyüşü: deneme notu (taslak)

Tarih: 2026-12-09. Bu bir deneme önerisidir, protokol değişikliği değildir. Ekip kararı ve pilot ölçümü bekliyor.

## Neden

Robotun en yüksek hızı 0,80 m/s (şu an ölçülen yaklaşık 0,55 m/s). Normal yürüyen birine (yaklaşık 1,0 m/s) yetişemiyor. Yürüyüş hızı 0,5 m/s civarına inerse yetişip mesajı verebiliyor. Bunun için katılımcıya elde tablet vermek yerine "müzedeymiş gibi yavaş yürü" yönergesini deniyoruz: baş dik ve kollar serbest kalıyor, yanal ölçüme ek gürültü binmiyor.

## Hedef tempo

Aşağıdaki sınırlar MODEL TAHMİNİDİR (5 m bölüm için, `FIZIBILITE_RESIMLI_GOREV.md`). İnsan verisi değildir.

| Robot hızı | Ölçümün alınabildiği en yüksek yürüyüş hızı | Hedeflenecek ortalama |
|---|---|---|
| 0,55 m/s | 0,44 m/s | 0,34 m/s |
| 0,65 m/s | 0,50 m/s | 0,40 m/s |
| 0,80 m/s | 0,55 m/s | 0,45 m/s |

Kronometreyle kontrol: 0,5 m/s, 10 m'yi 20 saniyede yürümek demek; 0,45 m/s yaklaşık 22 saniye.

10 m ve 13 m bölüm için sınırlar ayrıca hesaplanıyor (tasarım seçenekleri raporu).

## Yönerge (örnek metin)

"Bir müzede geziyormuş gibi düşünün. Karşıdaki tabloya doğru ağır ağır, rahat bir tempoyla yürüyün. Acele etmeyin, durmayın. Yürüyüşün sonunda tabloyla ilgili bir soru soracağız."

## Bugün denenecekler (robotsuz da yapılabilir)

1. Koridorun sonuna, ortaya bir resim asın (ayrıntısı bol; sayılacak ya da bulunacak bir şey olsun).
2. İki ya da üç kişi yönergeyle 10 m yürüsün; süreyi kronometreyle ölçün. İlk yürüyüşte geri bildirim vermeyin, kişinin kendi "müze temposunu" görün.
3. Sonra geri bildirim verin ("biraz daha yavaş" ya da "tamam, bu tempo") ve 3–4 yürüyüş daha ölçün.
4. Her yürüyüşün süresini not edin: kişi, yürüyüş numarası, süre, geri bildirim verildi mi.
5. Bakılacak üç şey:
   - Geri bildirimsiz ilk tempo kaç m/s?
   - Geri bildirimden sonra hedefe oturuyor mu, kaç yürüyüşte?
   - Art arda yürüyüşlerde hızlanma var mı?

## Deneyde nasıl kullanılır (öneri)

- Deneyden önce 3–4 robotsuz alıştırma yürüyüşü, süre geri bildirimiyle.
- Her yürüyüşte mesajdan önceki hız sınırın üstündeyse yürüyüş işaretlenir ve sonda tekrarlanır.
- Robotsuz yürüyüşlerde de aynı yönerge ve aynı resim görevi.
- Resimler yürüyüşlere rastgele dağıtılır; zor resimler hep aynı mesaja denk gelmemeli.

## Bilinen sınırlar

- Yavaş yürüyüş yanal salınımı artırır; kayma, mesajdan önceki gidişe göre ölçülmelidir.
- Kişi robot sesini duyunca hızlanabilir; yönerge bunu tek başına tutmaz, pilotta bakılmalı.
- Geçiş kontrolcüsü, güvenlik düzeltmeleri bitene kadar insanla koşulmamalıdır (bkz. `GAZEBO_PROVA_RAPORU.md`, "Bulunan hatalar").

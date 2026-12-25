# Dört yol planlayıcının karşılaştırılması: veri seti ve sonuçlar

Tarih: 25 Aralık 2026. Bu klasördeki CSV dosyalarını `veri_topla.py` üretir. Rapordaki sayılar `ozet.csv`, `gorevler.csv` ve `kontroller.csv` dosyalarından ya da adı verilen kaynak dosyadan gelir.

Açıklamalar iki türlü işaretlendi:

- **Doğrulandı:** açıklamayı gösteren kanıt yanında yazıyor.
- **Olası:** veriyle uyumlu ama kanıtlanmadı; neyin doğrulayacağı yanında yazıyor.

## 1. Özet

Altı bacaklı bir robot, simülasyondaki bir çilek serasında aynı hedefe dört planlayıcıyla yürüdü: A\*, Dijkstra, D\* Lite ve RRT\*. Ayrıca aynı arama kodları, robot olmadan, rastgele haritalarda ölçüldü.

- **Serada planlayıcı seçimi görev süresini az değiştiriyor.** Normal koşularda ortalamalar 35,3 s (A\*) ile 36,2 s (RRT\*) arasında. 40 koşunun 40'ı hedefe vardı.
- **Planlama süreleri çok farklı.** Aynı koşularda medyan planlama A\*'da 0,51 ms, D\* Lite'ta 0,82 ms, Dijkstra'da 1,68 ms, RRT\*'da 504 ms.
- **Geçit kapanınca dördü de yeni rota buldu** ve 20 koşunun 20'si hedefe vardı. Izgara planlayıcılar yeni rotayı ortalama 0,20–0,24 s'de, RRT\* 0,90 s'de yayınladı.
- **Harita büyüdükçe D\* Lite öne geçiyor.** Robot ilerleyip harita yalnızca gürültü kadar değiştiğinde 24 m'lik haritada medyan 10,4 ms'de yeniden planlıyor; A\* 166,8 ms harcıyor.
- **RRT\* varsayılan ayarıyla büyük haritada yetmiyor.** 24 m'de 30 haritanın 3'ünde rota buldu.
- **A\* ve RRT\* tarhlara fazla yaklaşıyor.** 60 ana koşunun 6'sında diz payı 2 cm'nin altına indi; altısı da A\* ya da RRT\* koşusu. En küçüğü 0,46 cm.

**Veri güvenilir mi?** Evet, yukarıdaki sonuçlar için. Özet CSV'lerdeki karşılaştırılan değerlerin hepsi ham dosyalardan yeniden hesaplanınca tuttu. Geçme ölçütü olan 69 kontrolün 64'ü geçti. Geçmeyen beşi bölüm 5'te açıklanıyor; hiçbiri ana koşuların bir değerini geçersiz kılmıyor. Tek açık soru, Gazebo'nun fizik çözücüsünün yazdığı hata iletileri (5.6): ölçülebilir bir etkileri görülmedi, ama etkisiz oldukları kanıtlanmadı.

## 2. Kurulum

**Robot.** Golem, 18 eklemli (6 bacak × 3) bir hexapod. Toplam kütlesi 665 g. En yüksek ileri hızı 0,075 m/s, en yüksek dönüş hızı 0,50 rad/s. Konumunu simülasyondan 1 cm gürültüyle alıyor. Engelleri 360 ışınlı, 10 Hz'lik bir lidarla görüyor; bu lidar gerçek robotta yok.

**Sera.** İçi 2,25 × 2,85 m. Her biri 0,15 × 0,75 m olan altı tarh var, geçitler 0,45 m genişliğinde. Robot (−0,9, 0,75) noktasında başlıyor, hedef (0,3, −0,6). Robot hedefe 0,1 m yaklaşınca görev bitiyor.

**Ortak ayarlar.** Dört planlayıcı aynı iskeleti (`planner_base.py`) kullanıyor:

| Ayar | Değer |
| --- | --- |
| Harita | 3 × 3 m, 0,05 m hücre |
| Engellerin şişirilmesi | 0,15 m |
| Yeniden planlama | 1 s'de bir; rota kapanırsa en erken 0,2 s sonra |
| İleri bakış (rotada hedeflenen nokta) | 0,12 m |
| Engelin unutulması (`forget_scans`) | 30 tarama (3 s) boyunca boş görünürse |

**Planlayıcılar.** A\*, Dijkstra ve D\* Lite 8 komşulu ızgarada en kısa rotayı arıyor. D\* Lite önceki aramasını saklayıp yalnızca değişen yeri onarıyor. RRT\* rastgele noktalardan bir ağaç kuruyor: 5.000 iterasyon, en fazla 0,2 m adım.

**Deneyler.**

| Deney | Neyi ölçüyor | Boyut |
| --- | --- | --- |
| 1. Ölçekleme | Harita büyüdükçe arama süresi. Gazebo yok, robot yürümüyor | 3, 6, 12, 24 m kenar; boyut başına 30 rastgele harita |
| 2. Kapanan geçit | Robot yoldayken önüne kutu konunca tepki | Planlayıcı başına 5 koşu, ayrıca 3 `eski` kontrol koşusu |
| 3. Normal sera | Engelsiz bir görevin süresi, yolu ve güvenlik payı | Planlayıcı başına 10 koşu |

Deney 1'de dört durum var. `ilk`: ilk planlama. `ayni`: robot 2 hücre ilerledi, harita aynı. `gurultu`: robot ilerledi, engel kenarları 1 cm gürültüyle oynadı. `engel`: robot ilerledi, rotanın önüne yeni tarh kondu. RRT\* bellek tutmadığı için yalnızca `ilk` durumunda ölçüldü.

**Planlama süresi**, planlama iş parçacığının işlemci süresidir; görselleştirme dahil değildir. Koşularda planlayıcı ayrı bir işlemci çekirdeğine sabitlendi (i5-13500H).

## 3. Yapılan adımlar

**Adım 1: ham veriyi güvene alma.** Ham klasörler yalnızca `/tmp` altındaydı. `~/rospider_ham_veri/` klasörüne kopyalandı ve `diff -r` ile karşılaştırıldı: fark yok, `d2`'de 23, `d3`'te 40 klasör var. `/tmp` silinse de veri artık kaybolmaz.

**Adım 2: veri setini kurma.** `veri_topla.py` 63 ham klasörü ve üç özet CSV'yi okuyup altı dosya üretiyor: 63 görev, 3.566 yeniden planlama, 31.486 yörünge örneği, 1.905 ölçekleme satırı, özet ve kontroller. Kaynaklara yazmıyor. Dosyalar silinip yeniden üretildiğinde aynı içerik çıktı, yani sonuçlar tekrar üretilebilir.

**Adım 3: denetleme.** `kontroller.csv` 126 satır: 64'ü geçti, 5'i geçmedi, 57'si bilgi. Bilgi satırlarının geçme ölçütü yok; çoğu aykırı değer listesi. Beklenen sayıların hepsi bulundu:

- Deney 3'te 40 başarılı koşu, deney 2'de 20 başarılı ana koşu ve 3 `eski` koşudan 1 başarı var.
- Deney 1'de 1.905 satır, `engel` durumunda 5 eksik harita ve 112 rotasız RRT\* satırı var.
- Üç ızgara planlayıcı 475 harita-durum çiftinin hepsinde aynı rota boyunu buldu.

`engel` durumundaki 5 eksik satır kayıp veri değil. Yeni tarh hedefi kapattığında betik o durumu atlıyor (doğrulandı: `planlayici_karsilastir.py` içinde bu durumu atlayan tek dal bu).

**Adım 4: bilinen tuzakları sınama.** Karşılaştırmaları etkileyenler:

| Tuzak | Bulunan | Bu rapordaki karar |
| --- | --- | --- |
| Odometre yolu 0,1 m'lik adımlarla artıyor | Deney 3'te 24 koşu 2,112–2,120 m, 16 koşu 2,213–2,219 m; arada hiç değer yok | Yol, `iz.csv`'den hesaplanan `Yurunen_Yol_m` ile karşılaştırılıyor |
| Düğüm sayısı her planlayıcıda başka şey | D\* Lite 407 planlamanın 206'sında 0 düğüm yazdı | Planlayıcılar düğümle sıralanmıyor |
| Simülasyon saati 0,1 s adımla ilerliyor | Bir zaman damgasını 5'e kadar satır paylaşıyor; tepki sürelerinin hepsi 0,1 s'nin katı | Yörüngede 0,1 s'de bir örnek var; 0,1–0,3 s'lik farklar yorumlanmıyor |
| RRT\* 8 yönle sınırlı değil | Deney 3'te ilk rotası ortalama 2,04 m, ızgara planlayıcılarda 2,19 m | Deney 1'de boylar aynı harita üzerinden ve başarı oranıyla veriliyor |
| `eski` koşular başka ayarla yapıldı | `forget_scans` = 1, planlayıcı başına bir koşu, RRT\* yok | Ayrı koşul (`eski_unutma`), ortalamalara girmiyor |
| Başarısız `eski` koşular 180 s'de kesildi | 179,7 s ve 179,6 s | Görev süresi, hız ve oran boş bırakıldı |
| Elle yapılan koşular çekirdeğe sabitlenmedi | Medyan planlama A\* 0,99 ms (deney 3'te 0,51 ms), Dijkstra 3,73 ms (1,68 ms) | Veri setine alınmadı |

`eski_sonuclar/` arşivi hiçbir hesaba girmedi. O dosyalarda planlayıcılar farklı saatlerle ölçülmüş ve bazı sürelere görselleştirme karışmıştı. Yeni ölçümde dördü de aynı saati kullanıyor ve kronometre yalnızca aramayı kapsıyor.

## 4. Sonuçlar

### 4.1 Deney 1: harita büyüdükçe

Medyan planlama süresi, ms. Izgara planlayıcılarda n = 30; `engel` durumunda 3 m için n = 29, 6 ve 24 m için n = 28.

| Durum | Planlayıcı | 3 m | 6 m | 12 m | 24 m |
| --- | --- | --- | --- | --- | --- |
| `ilk` | A\* | 2,47 | 10,94 | 44,24 | 172,26 |
| `ilk` | Dijkstra | 7,26 | 28,84 | 121,08 | 562,29 |
| `ilk` | D\* Lite | 8,58 | 42,48 | 139,42 | 640,11 |
| `ayni` | A\* | 2,18 | 9,75 | 42,91 | 171,20 |
| `ayni` | Dijkstra | 7,28 | 28,92 | 124,41 | 557,23 |
| `ayni` | D\* Lite | 0,26 | 0,61 | 1,54 | 4,72 |
| `gurultu` | A\* | 2,05 | 10,96 | 43,12 | 166,82 |
| `gurultu` | Dijkstra | 7,30 | 29,11 | 120,90 | 559,96 |
| `gurultu` | D\* Lite | 0,52 | 6,16 | 5,63 | 10,39 |
| `engel` | A\* | 3,19 | 10,09 | 45,11 | 170,64 |
| `engel` | Dijkstra | 7,07 | 28,63 | 120,98 | 559,10 |
| `engel` | D\* Lite | 13,31 | 19,22 | 37,58 | 47,32 |

RRT\*, yalnızca `ilk` durumu, ayar başına n = 30 harita. "Boy oranı", RRT\* rotasının aynı haritadaki A\* rotasına oranının medyanı; yalnızca RRT\*'ın rota bulduğu haritalardan hesaplandı.

| İterasyon / adım | Ölçü | 3 m | 6 m | 12 m | 24 m |
| --- | --- | --- | --- | --- | --- |
| 1.000 / 0,2 m | Süre (ms) | 77,65 | 55,66 | 43,33 | 34,88 |
|  | Rota bulunan harita | 30/30 | 23/30 | 4/30 | 0/30 |
|  | Boy oranı | 1,013 | 1,143 | 1,178 | – |
| 5.000 / 0,2 m (varsayılan) | Süre (ms) | 640,73 | 534,45 | 402,69 | 247,80 |
|  | Rota bulunan harita | 30/30 | 30/30 | 29/30 | 3/30 |
|  | Boy oranı | 0,943 | 0,997 | 1,192 | 1,236 |
| 5.000 / 0,8 m | Süre (ms) | 576,29 | 580,76 | 604,69 | 354,21 |
|  | Rota bulunan harita | 30/30 | 30/30 | 29/30 | 19/30 |
|  | Boy oranı | 0,943 | 0,950 | 0,969 | 1,205 |
| 15.000 / 0,2 m | Süre (ms) | 2935,25 | 2881,01 | 2534,53 | 1550,46 |
|  | Rota bulunan harita | 30/30 | 30/30 | 30/30 | 21/30 |
|  | Boy oranı | 0,940 | 0,951 | 1,047 | 1,318 |

Izgara planlayıcılar arasında ilk planlamada medyanı en düşük olan her boyutta A\*. Dijkstra aynı uzunlukta rotayı 2,6–3,2 katı sürede buluyor (harita başına oranların medyanı). D\* Lite ilk planlamada en yavaş ızgara planlayıcı, ama yeniden planlamada kazanıyor. Rotanın önüne engel çıktığında 3 m'de A\*'ın 4,07 katı, 24 m'de 0,29 katı süre harcıyor. Bu kazanç her haritada yok: 24 m'de oran 0,03 ile 1,91 arasında değişiyor.

RRT\* küçük haritada yaklaşık %6 kısa rota buluyor, çünkü 8 yönle sınırlı değil (doğrulandı: A\* ızgara kurallarıyla mümkün olan en kısa rotayı buluyor; daha kısası ancak bu kuralların dışına çıkarak olur). Harita büyüyünce varsayılan ayarın rotası ızgaradakinden uzun çıkıyor ve sonunda çoğu haritada hiç bulunamıyor. RRT\* süresinin büyük haritada düşmesi üstünlük değil: aynı iterasyonla daha küçük bir ağaç kuruluyor (medyan 3.523 düğümden 1.528'e). Kısalan sürenin nedeni olası olarak bu; iterasyon başına süreyi ölçmek doğrular.

### 4.2 Deney 2: kapanan geçit

Ortalama ± standart sapma, planlayıcı başına n = 5. `eski` koşular dahil değil.

| Ölçü | A\* | Dijkstra | D\* Lite | RRT\* |
| --- | --- | --- | --- | --- |
| Hedefe varan koşu | 5/5 | 5/5 | 5/5 | 5/5 |
| Görev süresi (s) | 55,4 ± 0,2 | 55,8 ± 0,2 | 55,8 ± 0,3 | 57,1 ± 0,2 |
| Yürünen yol (m) | 3,21 ± 0,02 | 3,28 ± 0,01 | 3,28 ± 0,02 | 3,25 ± 0,02 |
| Kutunun görülmesi (s) | 0,10 ± 0,00 | 0,08 ± 0,04 | 0,10 ± 0,00 | 0,10 ± 0,00 |
| Kutudan yeni rotaya (s) | 0,24 ± 0,09 | 0,20 ± 0,07 | 0,20 ± 0,00 | 0,90 ± 0,19 |
| Engel anındaki planlama (ms) | 1,41 ± 0,14 | 4,38 ± 0,56 | 8,19 ± 0,20 | 465,41 ± 22,31 |
| Toplam durma (s) | 1,40 ± 0,25 | 1,52 ± 0,36 | 1,70 ± 0,21 | 2,06 ± 0,59 |
| En küçük diz payı (cm) | 1,72 ± 1,06 | 4,79 ± 0,18 | 4,70 ± 0,16 | 2,37 ± 1,36 |
| En küçük diz payı, en kötü koşu (cm) | 0,46 | 4,55 | 4,45 | 0,49 |

Üç ızgara planlayıcının tepki süreleri arasındaki fark ölçüm çözünürlüğünün (0,1 s) altında, yani pratikte eşitler. RRT\*'ın 0,90 s'lik gecikmesi gerçek: tek bir planlaması 465 ms sürüyor ve yeni engel, süren planlama bitmeden hesaba katılamıyor (doğrulandı: `planner_base.py` haritanın o anki kopyasıyla planlıyor). Görev süresindeki 1,3–1,7 s'lik fazlası bir robot için küçük, ama her koşuda görülüyor: en hızlı RRT\* koşusu 56,9 s, en yavaş ızgara koşusu 56,1 s.

D\* Lite bu küçük haritada engel anında A\*'dan yavaş. Olası neden, değişen çok sayıda hücrenin çevresini tek tek onarması; adımların süresini ayrı ölçmek doğrular. Fark 7 ms olduğu için robotun davranışını etkilemiyor.

"Toplam durma" tek bir duruş değil, kutu konduktan sonraki bütün duruşların toplamı (doğrulandı: `engel_koy.py` duruşları topluyor). Bu yüzden yeni rota süresinden uzun ve tek başına engel tepkisi olarak okunmamalı.

### 4.3 Deney 3: normal sera koşuları

Ortalama ± standart sapma, planlayıcı başına n = 10.

| Ölçü | A\* | Dijkstra | D\* Lite | RRT\* |
| --- | --- | --- | --- | --- |
| Hedefe varan koşu | 10/10 | 10/10 | 10/10 | 10/10 |
| Görev süresi (s) | 35,3 ± 0,3 | 36,0 ± 0,1 | 36,0 ± 0,2 | 36,2 ± 0,3 |
| Yürünen yol (m) | 2,18 ± 0,02 | 2,23 ± 0,01 | 2,23 ± 0,01 | 2,18 ± 0,01 |
| İlk planlanan rota (m) | 2,185 ± 0,007 | 2,187 ± 0,001 | 2,187 ± 0,001 | 2,038 ± 0,015 |
| Yürünen / planlanan | 1,00 ± 0,01 | 1,02 ± 0,00 | 1,02 ± 0,00 | 1,07 ± 0,01 |
| Ortalama hız (m/s) | 0,0619 ± 0,0002 | 0,0620 ± 0,0002 | 0,0619 ± 0,0002 | 0,0603 ± 0,0004 |
| Yeniden planlama sayısı | 39,9 ± 1,0 | 40,1 ± 1,3 | 40,7 ± 1,6 | 37,3 ± 0,5 |
| İlk planlama (ms) | 0,65 ± 0,05 | 4,36 ± 1,11 | 6,24 ± 0,18 | 661,89 ± 19,33 |
| Medyan planlama (ms) | 0,51 ± 0,02 | 1,68 ± 0,09 | 0,82 ± 0,05 | 503,82 ± 12,77 |
| p95 planlama (ms) | 0,80 ± 0,16 | 3,53 ± 0,27 | 6,51 ± 0,89 | 650,80 ± 13,42 |
| En uzun planlama (ms) | 0,87 ± 0,16 | 4,57 ± 1,09 | 7,57 ± 1,17 | 676,01 ± 12,13 |
| Görev boyunca toplam planlama (ms) | 17,7 ± 1,4 | 69,1 ± 4,7 | 68,3 ± 6,6 | 18947,6 ± 342,3 |
| En küçük diz payı (cm) | 2,90 ± 0,91 | 5,07 ± 0,19 | 5,06 ± 0,19 | 3,29 ± 0,61 |
| En küçük diz payı, en kötü koşu (cm) | 0,77 | 4,72 | 4,56 | 1,90 |

Görev süreleri arasındaki en büyük fark 0,9 s, yani yaklaşık %3; pratikte önemsiz. Süreyi yürüyüş hızı belirliyor (doğrulandı: robot saniyede yaklaşık 6 cm yürüyor, ızgara planlayıcılar ise görev boyunca toplam 0,1 s'den az hesap yapıyor). A\*'ın 0,7 s'lik üstünlüğü, 5 cm kısa yürümesiyle açıklanıyor (doğrulandı: üç ızgara planlayıcının hızı aynı ve 5 cm, 0,062 m/s hızla 0,8 s ediyor).

RRT\* A\* kadar yol yürüdüğü halde 0,9 s geç varıyor. Bunun yaklaşık 0,66 s'si başlangıçta: ilk rota hesaplanana kadar robot duruyor (doğrulandı: rota yokken `planner_base.py` dur komutu veriyor ve görev süresi, yörüngedeki varış süresi ile ilk planlama süresinin toplamına 0,3 s içinde eşit). Kalan yaklaşık 0,3 s'nin nedeni incelenmedi. RRT\* ayrıca 36,2 s'lik görevin 18,9 s'sinde işlemci kullanıyor.

RRT\*'ın kısa planı (2,04 m) kısa yürüyüşe dönüşmüyor; robot planın %7 fazlasını yürüyor. Olası neden, ağacın her planlamada yeniden kurulması ve rotanın her saniye biraz değişmesi. Rotaların kendisi kaydedilmediği için kanıtlanamıyor; `/planned_path` kaydı doğrular.

### 4.4 Önceki raporla karşılaştırma

`docs/03_proje_inceleme_raporu.md` bölüm 3'ün tablolarındaki değerler bu veri setiyle uyuşuyor. Farklar:

| Önceki rapor | Bu veri seti | Açıklama |
| --- | --- | --- |
| Deney 3, RRT\* yürünen yol 2,19 ± 0,01 m | 2,18 ± 0,01 m | Ölçüm farkı yok: `deney3_sera.csv` ortalaması 2,1845 m, bu setinki 2,1844 m. Olası neden iki kez yuvarlama (2,1845 → 2,185 → 2,19) |
| 24 m'de engel çıkınca D\* Lite A\*'dan "yaklaşık 3 kat" hızlı | Oranların medyanı 0,29, yani yaklaşık 3,5 kat | Yuvarlama; sonuç aynı |
| 24 m'de robot ilerlerken D\* Lite "yaklaşık 15 kat" hızlı | Medyanların oranı 16, harita başına oranların medyanı 14 kat | İki hesap yolu arasındaki fark; sonuç aynı |
| "Algoritma seçimi görev süresini en çok 0,9 s değiştiriyor" | Deney 3'te doğru; deney 2'de 1,7 s | Cümle yalnızca normal koşular için geçerli |
| Seradaki en kısa rota "yaklaşık 2,5 m" (dünyalar bölümü) | İlk planlanan rota ızgarada 2,17–2,19 m | Önceki sayının nasıl hesaplandığı yazmıyor; düzeltilmesi önerilir |

## 5. Hatalar ve sorunlar

| No | Sorun | Veriye etkisi | Durum |
| --- | --- | --- | --- |
| 5.1 | Sıfır saniyelik "başarılı" RRT\* satırı | Yok (elle koşu, sete alınmadı) | Kod düzeltildi, satır duruyor |
| 5.2 | Robotun kapalı geçidi unutması | Yalnızca 3 `eski` koşu | Düzeltildi |
| 5.3 | `walker.py` kapanış hatası | Yok | Büyük ölçüde düzeltildi |
| 5.4 | RRT\*'ın büyük haritada rota bulamaması | Karşılaştırmayı sınırlıyor | Açık |
| 5.5 | A\* ve RRT\*'ın küçük diz payı | Gerçek sonuç, ölçüm hatası değil | Açık |
| 5.6 | Gazebo "LCP internal error" iletileri | Etki görülmedi, dışlanamadı | Açık |
| 5.7 | Planlayıcı kapanış iletisi | Yok | Açık, zararsız |
| 5.8 | Kayıt eksikleri | Bazı açıklamalar kanıtlanamıyor | Açık |
| 5.9 | Bu çalışma sırasında çıkanlar | Yok | Düzeltildi |

Geçmeyen kontroller: 39 (5.2), 98 (5.3), 102 (5.6), 106 (5.7) ve 125 (5.1).

### 5.1 Sıfır saniyelik RRT\* satırı

- **Nerede:** `gorev_selim.csv`, deneme `20261225-160527`: `Basari=1`, 0,00 s, 0,000 m, 0 yeniden planlama.
- **Neden (doğrulandı):** Robot önceki koşudan hedefte kalmıştı. Aynı hedefe giden A\* koşusu 16:05:14'te bitti, bu satır 16:05:27'de yazıldı. Planlayıcı o sırada robotun zaten hedefte olup olmadığına bakmıyordu.
- **Etki:** Elle yapılan bir koşu; veri setine girmiyor. Yanlışlıkla katılırsa elle yapılan RRT\* koşularının ortalama süresini yarıya indirir (0 ve 35,90 s).
- **Çözüm:** Kod `f4f9936` ile (16:14) düzeltildi. Hedefe iki tolerans boyundan yakın başlayan robot için görev açılmıyor. Satır, kaynak veri olduğu için silinmedi.

### 5.2 Kapalı geçidin unutulması

- **Nerede:** Deney 2'nin üç `eski` koşusu (`forget_scans` = 1).

| Koşu | Sonuç | Rota sıçraması | Yürünen yol (m) | Odometre yolu (m) | En küçük diz payı (cm) |
| --- | --- | --- | --- | --- | --- |
| A\* | 140,2 s'de vardı | 16 | 5,09 | 4,63 | −0,01 |
| Dijkstra | Varamadı, 180 s'de kesildi | 25 | 3,51 | 1,41 | −0,01 |
| D\* Lite | Varamadı, 180 s'de kesildi | 38 | 3,39 | 2,01 | −0,01 |

- **Belirti:** Rota boyu yaklaşık 1,1 m (kapalı geçitten) ile 2 m (çevreden) arasında gidip geliyor. Yeni ayarla yapılan 20 koşunun hepsinde yalnızca bir sıçrama var. Üç koşuda da diz tarha değdi.
- **Neden:** Belirtinin `forget_scans` ayarından geldiği doğrulandı: aynı dünya ve kutuyla 1 değerinde 3 koşunun 3'ü, 30 değerinde 20 koşunun 0'ı salındı. Mekanizma olası: kutunun kenarını sıyıran tek bir ışın kutuyu haritadan siliyor, robot geri dönünce kutuyu yeniden görüyor. Harita kaydı bunu doğrular.
- **Etki:** Bu koşular ayrı koşul olarak tutuldu. Robot 0,1 m'den kısa salınımlar yaptığı için odometre yolu gerçeğin çok altında kaldı (Dijkstra'da 1,41 m'ye karşı 3,51 m). Kontrol 39'daki 2,1 ve 2,3 cm'lik ani yer değiştirmeler de bu koşulardan: diz payı sıfırken başlıyorlar, yani tarha dayanan bacak kurtulurken oluşuyorlar.
- **Çözüm:** `ab5dca4` ile düzeltildi. Engel ancak 30 tarama boyunca boş görünürse siliniyor.

### 5.3 `walker.py` kapanış hatası

- **Nerede:** 63 ham klasörün 63'ünde, `walker.log.err`.
- **Neden (doğrulandı):** Kapanış sinyali ROS bağlamını kapatıyor, betik ardından `rclpy.shutdown()` çağrısını yineliyor. Log aynı hatayı yazıyor: "rcl_shutdown already called".
- **Etki:** Yok (doğrulandı). Kapanış sinyali her klasörde görev satırından 1,2–4,2 s sonra geldi ve `iz.csv` ile `ayak.json` 63 klasörde de tutarlı.
- **Durum:** `b187584` ile (20:18, deneylerden sonra) düzeltildi. Yine de seyrek bir hal açık kalmış olabilir. Üç koşuda (`d2/dlite_5`, `d2/rrtstar_1`, `d3/dlite_6`) ilk hata `ExternalShutdownException` değil `RCLError` idi ve yeni kod bu türü yakalamıyor (olası; konteynerde `walker.py`'yi art arda Ctrl+C ile kapatmak doğrular).
- **Öneri:** `main()` içinde, bağlam kapandıktan sonra gelen `RCLError` da yakalanabilir.

### 5.4 RRT\*'ın büyük haritada rota bulamaması

- **Nerede:** Deney 1'de 112 satır. Varsayılan ayarla 24 m'de 27/30, 12 m'de 1/30 harita.
- **Neden (doğrulandı):** Rota var, çünkü A\* aynı haritaların hepsinde buluyor. Sınır, iterasyon sayısı ile adım boyu: 24 m'de başarı varsayılan ayarla 3/30 iken 15.000 iterasyonla 21/30, 0,8 m adımla 19/30.
- **Etki:** RRT\* rota boyları yalnızca başarılı haritalardan geliyor. 24 m'deki varsayılan ayar sonucu üç haritaya dayanıyor ve genellenemez.
- **Çözüm:** Büyük haritada adımı ve iterasyonu harita boyuna göre artırmak. 15.000 iterasyon 24 m'de medyan 1550,46 ms sürdüğü için 1 s'lik yeniden planlama aralığını aşıyor. Sera (3 m) bu sorundan etkilenmiyor: 30/30.

### 5.5 A\* ve RRT\*'ın küçük diz payı

Projenin hedefi 2 cm. Altında kalan 6 ana koşu:

| Koşu | En küçük diz payı (cm) | Yaklaşılan tarh |
| --- | --- | --- |
| `d2/astar_5` | 0,46 | bed_1 |
| `d2/rrtstar_4` | 0,49 | bed_5 |
| `d2/astar_1` | 0,67 | bed_5 |
| `d3/astar_7` | 0,77 | bed_1 |
| `d2/rrtstar_2` | 1,87 | bed_5 |
| `d3/rrtstar_4` | 1,90 | bed_1 |

- **Neden, birinci kısım (doğrulandı):** Payı yürüyüş değil, gövdenin izlediği yol belirliyor. 60 ana koşuda en küçük diz payı, gövde merkezinin en küçük payından 13,6–14,0 cm eksik (r = 0,998). Altı koşuda da yaklaşan parça sol orta bacağın dizi.
- **Neden, ikinci kısım (doğrulandı):** Planlayıcı bu yakınlığa izin veriyor. Şişirme payı 0,15 m, ama ayaklar gövde merkezinden 0,172–0,180 m'ye uzanıyor.
- **Neden A\* ve RRT\*, neden Dijkstra değil (olası):** A\* ile Dijkstra aynı uzunlukta rota buluyor (2,185 m ve 2,187 m), ama eşit uzunluktaki rotalardan farklısını seçiyor olabilirler. RRT\* ise köşeye yakın kestirme çizebiliyor. Rotalar kaydedilmediği için kanıt yok; `/planned_path` kaydı doğrular.
- **Etki:** Ana koşuların hiçbirinde temas olmadı. Dijkstra ve D\* Lite'ın 4,5 cm'lik payı bu yüzden algoritma üstünlüğü sayılmamalı.
- **Çözüm:** Şişirmeyi 0,20 m yapmak 0,45 m'lik geçitleri kapatıyor (önceki rapor, 2. adım). Daha uygun yol, tarha yakın hücrelere ek maliyet vermek. Bu, planlayıcı kodunda değişiklik ve yeni koşular gerektirir.

### 5.6 Gazebo "LCP internal error" iletileri

- **Nerede:** 63 klasörün 63'ünde, `gazebo.log`: klasör başına 41–149, toplam 4.913 ileti. 1.797'si (59 klasörde) eklem denetleyicisi yüklendikten sonra. Önceki raporda geçmiyor.
- **Neden (olası):** ODE'nin "world" çözücüsü bazı temaslarda sayısal olarak zorlanıyor; 5 g'lık bacak parçaları bunu kolaylaştırıyor olabilir. Parça kütlelerini artırıp ileti sayısına bakmak doğrular.
- **Etki:** Görülmedi. Ana koşularda robot 0,1 s'de en çok 1,17 cm yer değiştirdi, yani sıçrama yok. İleti sayısının görev süresiyle ilişkisi yok (r = −0,01, n = 60). En küçük diz payıyla zayıf bir ilişki var (r = 0,27): çok ileti olan koşularda pay daha büyük, yani zarar yönünde değil. İletilerde zaman damgası olmadığı için kaçının yürürken oluştuğu bilinmiyor.
- **Öneri:** Bir koşunun `gazebo.log` satırlarını zaman damgasıyla kaydetmek.

Aynı logdaki 2.331 `ff_velocity_scale` ve `allow_nonzero_velocity_at_trajectory_end` uyarısı eklem denetleyicisinin açılış ayarlarıyla ilgili. Her koşuda aynılar ve karşılaştırmayı etkilemiyorlar.

### 5.7 Planlayıcının kapanış iletisi

- **Nerede:** 5 klasör: `d2/astar_2`, `d3/dijkstra_3`, `d3/dijkstra_6`, `d3/dlite_3`, `d3/dlite_8`. İleti: "cannot use Destroyable because destruction was requested".
- **Neden (olası):** Düğüm kapanırken ikinci iş parçacığı silinen bir ROS nesnesini kullanmaya çalışıyor. Kapanışta `executor.shutdown()` sonrası beklemeyi izlemek doğrular.
- **Etki:** Yok (doğrulandı): ileti 5 klasörde de görev satırından sonra.
- **Öneri:** Zararsız. İstenirse `planner_base.py` `run()` içinde düğüm silinmeden önce iş parçacıklarının bitmesi beklenebilir.

### 5.8 Kayıt eksikleri

- **Parametreler ham klasöre yazılmıyor.** `forget_scans` değeri yalnızca `deney2_kapanan_gecit.csv` içinde var.
- **Kod sürümü yazılmıyor.** Deney 2 koşuları 16:51–17:03 arasında yapıldı, ilgili düzeltme 17:21'de commit edildi. Koşuların o kodla yapıldığı dosyalardan kanıtlanamıyor; davranış (20/20 tek sıçrama) bununla uyumlu.
- **Rotalar kaydedilmiyor,** yalnızca boyları var. 4.3 ve 5.5'teki iki açıklama bu yüzden "olası" kaldı.
- **Öneri:** `deney_kosusu.sh` her koşuda parametreleri, `git rev-parse HEAD` çıktısını ve `/planned_path` konusunu kaydetsin.

### 5.9 Bu çalışma sırasında çıkanlar

- **Ham veri yalnızca geçici klasördeydi.** Bir yeniden başlatma 63 koşuyu silebilirdi. Kopyalandı (adım 1).
- **Betiğin ilk sürümü iki kontrolü yanlış sınıflandırdı.** Ani yer değiştirme kontrolü ana ve `eski` koşuları birlikte sayıyordu, 5.7'deki ileti de "diğer hatalar" arasındaydı. İkisi ayrıldı. Eşikler ve veri değiştirilmedi.

## 6. Bu veri neyi kanıtlamaz

- **Gerçek robotu.** Konum neredeyse kusursuz, lidar yalnızca simülasyonda var, servo ve zemin modelleri yaklaşık.
- **Başka seraları.** Deney 2 ve 3'te tek sera, tek başlangıç, tek hedef ve tek kutu yeri var. Koşular arası sapma yalnızca bu düzendeki tekrarlanabilirliği gösterir.
- **Büyük bir gerçek serayı.** Deney 1'in haritaları rastgele; düzenli sıralar farklı sonuç verebilir. Deney 1'de robot yürümedi.
- **Algoritmaların mutlak hızını.** Süreler bu Python koduna ve bu işlemciye ait. Aynı anda birden çok ölçüm çalıştı (deney 1'de 4 süreç, deney 2 ve 3'te en çok 3 koşu); tek başına çalışınca süreler değişebilir.
- **Küçük farkları.** Deney 2'de n = 5. Tepki sürelerinde 0,1 s'lik, görev sürelerinde birkaç 0,1 s'lik farktan sonuç çıkarılmamalı.
- **`eski` ayarın planlayıcılar arasındaki farkını.** Planlayıcı başına bir koşu var, RRT\* hiç denenmedi.
- **RRT\*'ın yeniden planlama davranışını.** Deney 1'de yalnızca ilk planlaması ölçüldü.

## 7. Grafik rehberi

| Soru | Grafik türü | Dosya | Sütunlar | Süzgeç |
| --- | --- | --- | --- | --- |
| Harita büyüdükçe ilk planlama ne kadar uzuyor? | Çizgi, iki eksen de logaritmik, medyan | `ozet.csv` | x: `Kenar_m`, y: `Medyan`, renk: `Planlayici` | `Deney`=1, `Durum`=ilk, `Metrik`=Sure_ms; RRT\* için `RRT_Iterasyon`=5000 ve `RRT_Adim_m`=0.2 |
| D\* Lite'ın belleği ne zaman işe yarıyor? | Duruma göre yan yana çizgi grafikler, y logaritmik | `ozet.csv` | x: `Kenar_m`, y: `Medyan`, renk: `Planlayici`, panel: `Durum` | `Deney`=1, `Metrik`=Sure_ms, `Planlayici`≠RRT\* |
| D\* Lite'ın kazancı haritadan haritaya ne kadar değişiyor? | Kutu grafiği, y logaritmik | `olcekleme.csv` | x: `Kenar_m`, y: `Sure_ms`, renk: `Algoritma` | `Durum`=engel, `Algoritma` = A\* ya da D\* Lite |
| RRT\* hangi ayarla ne kadar başarılı? | Gruplu çubuk, y 0–1 | `ozet.csv` | x: `Kenar_m`, y: `Ortalama`, renk: `RRT_Iterasyon` ve `RRT_Adim_m` | `Deney`=1, `Planlayici`=RRT\*, `Metrik`=Rota_Bulundu |
| RRT\* rotası A\*'dan kısa mı? | Nokta grafiği, 1,0'da yatay çizgi | `ozet.csv` | x: `Kenar_m`, y: `Medyan`, renk: ayar, etiket: `n` | `Deney`=1, `Planlayici`=RRT\*, `Metrik`=Yol_A\*\_Orani |
| Planlayıcı görev süresini değiştiriyor mu? | Kutu grafiği ve tek tek noktalar | `gorevler.csv` | x: `Planlayici`, y: `Gorev_Suresi_s`, panel: `Kosul` | `Kosul` = normal ya da kapanan_gecit |
| Planlama süresi görev boyunca nasıl değişiyor? | Çizgi, y logaritmik | `planlamalar.csv` | x: `Planlama_Sirasi`, y: `Planlama_Suresi_ms`, renk: `Planlayici` | `Kosul`=normal, `Kosu`=1 |
| Planlama süreleri nasıl dağılıyor? | Birikimli dağılım, x logaritmik | `planlamalar.csv` | x: `Planlama_Suresi_ms`, renk: `Planlayici` | `Kosul`=normal |
| Robot hangi yolu izledi? | Eşit ölçekli x-y çizgisi | `yorungeler.csv` | x: `X_m`, y: `Y_m`, renk: `Planlayici`, çizgi: `Kosu` | `Kosul` = normal ya da kapanan_gecit |
| Hangi planlayıcı tarhlara yaklaşıyor? | Nokta grafiği, 0,02 m'de hedef çizgisi | `gorevler.csv` | x: `Planlayici`, y: `En_Kucuk_Diz_Payi_m`, panel: `Kosul` | `Kosul`≠eski_unutma |
| Diz payını ne belirliyor? | Saçılım | `gorevler.csv` | x: `En_Kucuk_Merkez_Payi_m`, y: `En_Kucuk_Diz_Payi_m`, renk: `Planlayici` | `Kosul`≠eski_unutma |
| Pay koşunun neresinde küçülüyor? | Çizgi | `yorungeler.csv` | x: `Zaman_s`, y: `Diz_Payi_m`, renk: `Planlayici` | `Kosul`=normal, `Kosu`=7 (A\*'ın bu deneydeki en kötü koşusu) |
| Unutma hatası nasıl görünüyor? | Basamak çizgisi, iki panel | `planlamalar.csv` | x: `Planlama_Sirasi`, y: `Rota_Boyu_m` | `Planlayici`=Dijkstra; `Kosul`=eski_unutma ve `Kosul`=kapanan_gecit, `Kosu`=1 |
| Engel çıkınca ne kadar sürede tepki veriliyor? | Çubuk ve standart sapma | `ozet.csv` | x: `Planlayici`, y: `Ortalama`, hata çubuğu: `Std_Sapma` | `Kosul`=kapanan_gecit, `Metrik`=Yeni_Rota_s |

Uyarılar:

- Planlama süresini doğrusal eksende çizmeyin; RRT\* diğerlerini görünmez yapar.
- Düğüm sayısını planlayıcılar arasında karşılaştıran grafik çizmeyin.
- RRT\* rota boyunu gösterirken başarı oranını da yazın.

## 8. Veri sözlüğü

Bütün dosyalar UTF-8, virgülle ayrılmış, ondalık ayırıcı nokta. Boş hücre, değerin ölçülmediğini ya da anlamsız olduğunu gösterir.

**Ortak kimlik sütunları** (`gorevler.csv`, `planlamalar.csv`, `yorungeler.csv`):

| Sütun | Anlam |
| --- | --- |
| `Deney` | 2 = kapanan geçit, 3 = normal sera (`ozet.csv`'de ayrıca 1 = ölçekleme) |
| `Kosul` | `normal`, `kapanan_gecit` ya da `eski_unutma` (`ozet.csv`'de ayrıca `rastgele_harita`) |
| `Planlayici` | `A*`, `Dijkstra`, `D* Lite`, `RRT*` |
| `Kosu` | Koşu numarası; `eski` = eski unutma ayarıyla kontrol koşusu |

### `gorevler.csv`: görev başına bir satır (63)

| Sütun | Birim | Anlam |
| --- | --- | --- |
| `Ham_Klasor` | – | `~/rospider_ham_veri/` altındaki klasör |
| `Basari` | 0/1 | Hedefe vardı mı |
| `Gorev_Suresi_s` | s | İlk planlamadan varışa, simülasyon saati. Başarısız koşuda boş |
| `Yurunen_Yol_m` | m | `iz.csv`'den: son sayılan noktadan en az 5 mm uzaklaşınca eklenen mesafelerin toplamı |
| `Odometre_Yolu_m` | m | Planlayıcının kendi sayacı, yaklaşık 0,1 m adımla artar |
| `Ilk_Rota_m` | m | İlk planlanan rotanın boyu |
| `Yurunen_Planlanan_Orani` | oran | `Yurunen_Yol_m` / `Ilk_Rota_m`. Deney 2'de çevreden dolaşma da içinde. Başarısız koşuda boş |
| `Ortalama_Hiz_m_s` | m/s | `Yurunen_Yol_m` / `Gorev_Suresi_s`. Başarısız koşuda boş |
| `Yeniden_Planlama_Sayisi` | adet | İlk planlama dahil bütün planlamalar |
| `Ilk_Planlama_ms` | ms | İlk planlamanın işlemci süresi |
| `Medyan_Planlama_ms`, `P95_Planlama_ms`, `Maks_Planlama_ms` | ms | Koşudaki planlama sürelerinin medyanı, %95'liği ve en büyüğü |
| `Toplam_Planlama_ms` | ms | Koşudaki planlama sürelerinin toplamı |
| `Medyan_Dugum` | adet | Medyan düğüm sayısı; anlamı planlayıcıya göre değişir (bkz. `Dugum_Sayisi`) |
| `Rotasiz_Planlama_Sayisi` | adet | Rota bulunamayan planlamalar |
| `Rota_Sicramasi_Sayisi` | adet | Rota boyu bir öncekinden 0,5 m'den fazla farklı olan planlamalar |
| `En_Kucuk_Diz_Payi_m`, `En_Kucuk_Ayak_Payi_m` | m | Dizin ve ayağın tarha, duvara ya da kutuya en küçük yatay mesafesi. 0 ya da negatif = temas |
| `En_Kucuk_Merkez_Payi_m` | m | Aynı ölçü, gövde merkezi için |
| `Kutu_Gorulme_s` | s | Kutu konduktan lidarın onu ilk görmesine. Yalnızca deney 2, çözünürlük 0,1 s |
| `Yeni_Rota_s` | s | Kutu konduktan kutudan geçmeyen ilk rotaya. Yalnızca deney 2, çözünürlük 0,1 s |
| `Durma_s` | s | Kutu konduktan sonraki bütün duruşların toplamı; hedefteki son duruş hariç. Yalnızca deney 2 |
| `Engel_Ani_Planlama_ms`, `Engel_Ani_Dugum` | ms, adet | Rota boyunun ilk kez 0,5 m'den fazla uzadığı planlama. Yalnızca deney 2 |
| `Not` | – | Boş bırakılan değerlerin nedeni |

### `planlamalar.csv`: yeniden planlama başına bir satır (3.566)

| Sütun | Birim | Anlam |
| --- | --- | --- |
| `Planlama_Sirasi` | – | Koşu içindeki sıra, 1'den başlar |
| `Planlama_Suresi_ms` | ms | Aramanın işlemci süresi |
| `Dugum_Sayisi` | adet | A\* ve Dijkstra: genişletilen hücre. D\* Lite: yalnızca o onarımda genişletilen hücre, çoğu kez 0. RRT\*: ağaçtaki düğüm |
| `Rota_Boyu_m` | m | Robotun o anki yerinden hedefe planlanan rota |

### `yorungeler.csv`: 0,1 s'de bir örnek (31.486)

| Sütun | Birim | Anlam |
| --- | --- | --- |
| `Zaman_s` | s | İlk hareket komutundan sonra geçen süre. Görev süresi ilk planlamayla başladığı için RRT\*'da yaklaşık 0,7 s kayık. Varıştan sonraki duruş da içinde |
| `X_m`, `Y_m` | m | Gövde merkezinin gürültüsüz konumu, dünya çerçevesi |
| `Yaw_rad` | rad | Gövdenin yönü, −π ile π arası |
| `Merkez_Payi_m`, `Ayak_Payi_m`, `Diz_Payi_m` | m | O andaki en küçük mesafeler. Aynı damgalı satırlardan ilki alındığı için koşunun en küçüğü burada kaçabilir; en küçük değerler için `gorevler.csv` kullanılmalı |

### `olcekleme.csv`: deney 1 (1.905)

| Sütun | Birim | Anlam |
| --- | --- | --- |
| `Kenar_m` | m | Kare haritanın kenarı |
| `Harita` | – | Harita numarası (0–29), rastgele üretecin tohumu |
| `Elenen_Harita` | adet | Bu haritadan önce rotası olmadığı için atılan haritalar |
| `Dolu_Oran` | oran | Şişirmeden sonra dolu hücrelerin oranı |
| `Durum` | – | `ilk`, `ayni`, `gurultu`, `engel` (bölüm 2) |
| `Algoritma` | – | Planlayıcı, diğer dosyalardaki `Planlayici` ile aynı adlar |
| `Iterasyon`, `Adim_m` | adet, m | RRT\* ayarı; diğerlerinde boş |
| `Sure_ms` | ms | Aramanın işlemci süresi, ızgara dönüşümü dahil |
| `Dugum` | adet | `Dugum_Sayisi` ile aynı anlam |
| `Yol_m` | m | Rota boyu; rota yoksa boş |
| `Rota_Bulundu` | 0/1 | `Yol_m` dolu mu |

### `ozet.csv`: grup ve metrik başına bir satır

| Sütun | Birim | Anlam |
| --- | --- | --- |
| `Kenar_m`, `Durum`, `RRT_Iterasyon`, `RRT_Adim_m` | m, –, adet, m | Yalnızca deney 1; diğerlerinde boş |
| `Metrik` | – | `gorevler.csv` ya da `olcekleme.csv` sütununun adı. Ek olarak `Sure_A*_Orani` ve `Yol_A*_Orani`: aynı harita ve durumda A\*'a oran |
| `n` | adet | Değeri olan koşu ya da harita sayısı |
| `Ortalama`, `Medyan`, `Min`, `Maks` | `Birim` | Grubun istatistikleri |
| `Std_Sapma` | `Birim` | Örneklem standart sapması (n − 1); n = 1 ise boş |
| `Birim` | – | Metriğin birimi |

### `kontroller.csv`: kontrol başına bir satır (126)

| Sütun | Anlam |
| --- | --- |
| `No` | Kontrol numarası |
| `Kontrol` | Neyin denetlendiği |
| `Beklenen`, `Bulunan` | Beklenen ve bulunan değer |
| `Gecti` | `evet`, `hayir` ya da `bilgi` (geçme ölçütü yok) |
| `Not` | Koşu adları ve açıklama |

Aykırı değerler, çeyrekler arası açıklığın 1,5 katından uzaktaki değerlerdir. Hiçbiri veriden çıkarılmadı.

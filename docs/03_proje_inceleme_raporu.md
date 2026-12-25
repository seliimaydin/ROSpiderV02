# ROSpiderV02 Proje İnceleme Raporu

Son güncelleme: 25 Aralık 2026. Bu rapor repo'da tutulur ve diğer değişiklikler gibi dal + PR ile güncellenir.

## Özet

ROSpiderV02 çalışır durumda. Bu proje, ROS 2 Humble ve Gazebo Classic üzerinde 18 eklemli (6 bacak × 3) bir hexapod simülasyonudur. Robot, robot ölçeğindeki bir çilek serasında (istenirse eski labirentte) hedefe dört farklı yol planlayıcıyla yürür: A\*, Dijkstra, D\* Lite ve RRT\*. Her planlayıcı sonuçlarını CSV dosyasına yazar. 8 paketin hepsi 8 Aralık 2026'daki son `colcon build` çalıştırmasında hatasız derlendi.

**15 Aralık güncellemesi:** 14–15 Aralık'ta (PR #5) robot modeli basılan mwilmar gövdesine geçti ve eklemler servo gibi sürülmeye başladı. Planlayıcılar ve C++ kodu değişmedi; aşağıdaki benchmark bulguları hâlâ geçerli. 15 Aralık'ta yeni modelle derleme hatasız bitti. Robot ayakta duruyor ve A\* ile yürüyor. Hedefe bazen varıyor, bazen planlayıcı yolu karıştırıp robotu durduruyor.

**19 Aralık güncellemesi:** 15 Aralık’ta (PR #6) `walker.py` baştan yazıldı. Yürüyüş artık ters kinematiğe dayanıyor ve hesabı ROS’tan bağımsız `gait_core.py` dosyasında; bu kod ileride mikrodenetleyiciye taşınacak. 16 Aralık’ta (PR #7) varsayılan parkur 2,25 × 2,85 m’lik bir çilek serası oldu. Dört planlayıcı da serada hedefe vardı (36–55 s). Labirentte A\* yeni yürüyüşle yaklaşık 4,4 dakikada hedefe ulaştı; eski yürüyüşle ulaşamıyordu.

En önemli beş bulgu:

1. **Benchmark verileri algoritmaları adil karşılaştırmıyor (24 Aralık'ta düzeldi, ayrıntı aşağıda).** RRT\* simülasyon zamanını, diğer üç planlayıcı duvar saatini kullanıyor. CSV'ye görev başına değil, her yeniden planlamada (1–2 s'de bir) satır yazılıyor ve satırlarda deneme kimliği yok.
2. **"D* Lite" aslında hedeften başlayan bir A*.\*\* Her yeniden planlamada sıfırdan arıyor. D\* Lite'ı tanımlayan artımlı onarım (rhs değerleri, km anahtarı) yok. Raporda ya da sunumda bu adla anılması yanıltıcı olur. (25 Aralık'ta düzeldi: artımlı D\* Lite yazıldı, ayrıntı 2. adımda.)
3. **Eski ortak CSV'deki 3.924 satırın 1.304'ü (%33) sıfır uzunluklu rota.** Bu satırlarda planlayıcı yol bulamamış. Dijkstra satırlarının yarısı (681 / 1.368) böyle.
4. **Gerçek robot tarafı basılan robota uymuyor.** C++ düğüm (`hexapod_controller_node`) açılışta çöküyor, çünkü aynı parametre aynı düğümde birden fazla kez declare ediliyor. Servo sürücüsü Dynamixel SDK ile yazılmış, oysa robot MG90S servo kullanıyor. IK parametreleri (`hexapod.yaml`: coxa 0,059 / femur 0,108 / tibia 0,088 m) yeni bacak ölçüleriyle (0,030 / 0,045 / 0,073 m) uyuşmuyor. Simülasyonu etkilemez, ama gerçek donanıma geçişi engeller.
5. **Repo'nun önemli bir kısmı ROS 1'den kalma ya da kullanılmıyor.** Bunlar `hexapod_bringup`, `hexapod_navigation`, `hexapod_control`, iki video ve projeyle ilgisiz üç doküman (`x1–x3.md`). Simülasyonun gerçekten kullandığı kısım küçük: 1 başlatma betiği, 1 robot modeli, `walker.py` ve 4 planlayıcı.

## Mimari

Simülasyon üç ayrı terminalde başlatılan üç süreçten oluşuyor ve aralarında bir launch dosyası yok. `start_golem.sh` Gazebo'yu, seçilen dünyayı (varsayılan çilek serası, `start_golem.sh maze` ile labirent), robotu ve eklem kontrolcülerini açıyor; robotu z = 0,01 m'de doğuruyor ve en son bir duruş komutu gönderiyor. Servolar torksuz başladığı için bu komut gelene kadar robot yere çöküyor. `walker.py` yürüyüşü üretiyor. Seçilen planlayıcı da `src/hexapod_controller` klasöründen `python3` ile çalıştırılıyor.

Üç süreç bir döngü kuruyor: planlayıcı, walker ve Gazebo (3 süreç, 4 ROS konusu).

```mermaid
flowchart LR
    G["Gazebo<br/>start_golem.sh"]
    P["Planlayıcı<br/>*_planner.py"]
    W["walker.py"]
    G -- "/scan, /odom" --> P
    P -- "/cmd_vel" --> W
    W -- "/hexapod_joint_group_controller/joint_trajectory" --> G
```

Planlayıcı lidar ve gerçek konumla haritasını güncelliyor, `/cmd_vel` ile hız komutu veriyor. `walker.py` bu komutu ters kinematikle 18 eklem açısına çevirip 50 Hz’de `/hexapod_joint_group_controller/joint_trajectory` konusuna yayınlıyor. Repo kökü aynı zamanda colcon çalışma alanı; kurulum Ubuntu 24.04'te distrobox içindeki 22.04 ortamında, 22.04'te ise doğrudan yapılıyor.

## Paketler ve bileşenler

Sekiz ROS paketinden yalnızca üçü simülasyon akışında kullanılıyor. Diğerleri, projenin türetildiği ROS 1 hexapod kod tabanından yarım taşınmış durumda (`hexapod_controller/package.xml` içinde hâlâ Kevin Ochs bakımcı olarak yazılı).

| Paket | İçerik | Simülasyonda kullanılıyor mu | Durum |
| --- | --- | --- | --- |
| `hexapod_controller` | `walker.py`, 4 planlayıcı, `odom_brute_force.py`, C++ IK / yürüyüş / servo sürücüsü | Python dosyaları evet | C++ düğüm yalnızca gerçek robot için; açılışta çöküyor ve Dynamixel servolara göre yazılmış |
| `hexapod_description` | Robot modeli (`hexapod_model.xacro`), mwilmar baskı mesh'leri (CC BY), eski PhantomX mesh'leri, parametre YAML'ları | Evet, yalnızca `hexapod_model.xacro` | `phantomX_model`, `razbot_model`, `hexapod.urdf.xacro` kullanılmıyor. phantomX\_model hâlâ position arayüzünü kullanıyor, ortak kontrolcü YAML'ı ile uyuşmuyor |
| `hexapod_gazebo` | `greenhouse.world` (varsayılan), `maze.world`, `phantomx_control.yaml` (JointTrajectoryController ve servo PID kazançları), Python launch dosyaları. Dünyalarda ODE "world" çözücüsü ayarlı | Dünya ve YAML evet | Launch dosyaları `start_golem.sh`'nin alternatifi, hiçbir yerde anlatılmıyor. Robotu 0,15–0,2 m'den doğuruyor ve duruş komutu göndermiyor; yeni modelde robot ayakta duramıyor |
| `hexapod_msgs` | 6 özel mesaj (`LegsJoints`, `FeetPositions` vb.) | Hayır | C++ düğüm ve teleop için gerekli |
| `hexapod_teleop_joystick` | Joystick'ten `/cmd_vel` üreten C++ düğüm | Hayır | Derleniyor, test edilmemiş |
| `hexapod_control` | `controllers.yaml` (ament\_python) | Hayır | Eklem adları modelle uyuşmuyor (`right_front_coxa_joint` ↔ `coxa_joint_RF`) |
| `hexapod_bringup` | Gerçek robot launch dosyaları, EKF ayarı | Hayır | `.launch` uzantılı Python dosyaları; var olmayan `hexapod_sound` paketine bağımlı |
| `hexapod_navigation` | Nav2 costmap ve planner ayarları | Hayır | `move_base.launch` var olmayan `nav2_planner_params.yaml`'ı arıyor; `map.yaml`'ın `map.pgm` dosyası yok |

### Robot modeli: Golem (mwilmar gövdesi)

- **Gövde:** mwilmar "Remix body for Hexapod" baskı parçaları (CC BY). Toplam 665 g, gövde 372 g. Her bacak coxa (0,030 m) → femur (0,045 m) → tibia (0,073 m, servo milinden ayak ucuna ölçülen) zinciri.
- **Eklemler:** MG90S servoyu taklit ediyor. `joint_trajectory_controller` efor arayüzüyle sürüyor: PID p = 3, d = 0,02, tork sınırı 0,176 N·m, sönüm 0,0168 (yüksüz 10,47 rad/s). Tibia 0 ile π rad arası, diğer eklemler ±1,57 rad.
- **Fizik:** İki dünya da (`greenhouse.world`, `maze.world`) ODE "world" çözücüsünü kullanıyor (1 ms adım). Varsayılan "quick" çözücü 5 g'lık bacak parçalarıyla patlıyor.
- **Lidar:** Yalnızca simülasyonda var; gerçek robotta lidar yok. 360 ışın, 10 Hz, 0,05–12 m menzil, `/scan` konusuna yayın yapıyor. Kütlesi ihmal edilebilir ve görünmez. Gövde sallanınca yeri görmesin diye `base_link`'in 0,4 m üstünde, yani yerden yaklaşık 0,45 m yüksekte. Bundan alçak bir engeli göremez. Labirent duvarları 0,5 m, sera duvarları 0,7 m yüksekliğinde; seradaki 20 cm’lik tarhların üstüne bu yüzden 0,7 m’lik görünmez bir çarpışma kutusu kondu.
- **Konum:** `gazebo_ros_p3d` eklentisi 50 Hz'de robotun dünyadaki gerçek konumunu `/odom` olarak yayınlıyor (σ = 0,01 gürültü). Yani planlayıcılar kusursuz konumla çalışıyor; SLAM ya da odometri hatası yok.

### Yürüme: walker.py

`walker.py` 15 Aralık'ta (PR #6) baştan yazıldı. Artık `/cmd_vel` komutunun büyüklüğünü de kullanıyor: ileri, yan ve dönme hızını (linear.x, linear.y, angular.z) 50 Hz'de ters kinematikle 18 eklem açısına çeviriyor. Yürüyüş tripod: RF, LM, RR ile LF, RM, LR sırayla kalkıyor. Yerdeki ayaklar gövdenin hareketine göre geriye kayıyor, havadaki ayak yumuşak bir eğriyle 20 mm kalkıp bir sonraki basma noktasına iniyor. Planlayıcının gönderdiği büyük komutlar robotun sınırına indiriliyor: en fazla 0,075 m/s ileri ve 0,50 rad/s dönüş. 0,3 s komut gelmezse robot duruyor ve ayaklarını başlangıç duruşuna topluyor.

Hesabın tamamı ROS’tan bağımsız `gait_core.py` dosyasında; `walker.py` yalnızca ROS kabuğu. Böylece aynı hesap ileride mikrodenetleyiciye C/C++ olarak taşınabilir. Bacak ölçüleri basılan parçalardan ölçüldü: coxa 30,49 mm, femur 45,39 mm, tibia 73,1 mm. Adım uzunluğu (0,03 m), adım yüksekliği (0,02 m), çevrim süresi (0,8 s), gövde yüksekliği ve ayak uzaklığı ROS parametresi. `test/test_gait_core.py` 6 testle IK’nın doğruluğunu (1.000 noktada FK(IK(p)) hatası < 0,5 mm), yerdeki ayakların kaymadığını ve robotun durunca toparlandığını kontrol ediyor.

Arayüzsüz Gazebo’da ölçülen: ileri 0,076 m/s, 15 saniyede 0,02 rad yön sapması, eklem takip hatası ortalama 0,007 rad. Eski yürüyüşte bu değerler 0,009 m/s, 1,7 rad ve 1,19 rad’a kadardı.

### Dünyalar: greenhouse.world ve maze.world

**Çilek serası (varsayılan):** robot ölçeğinde, içi 2,25 × 2,85 m. Üçer tarhlık iki blok halinde altı tarh var, her biri 0,15 × 0,75 m. Hiçbiri duvara değmiyor; çevre yolu, koridorlar ve bloklar arasındaki ana yol 0,45 m genişliğinde, yani hedefe birden fazla rota var. Robot sol kenar koridorda (−0,9, 0,75) noktasında doğuyor, hedef (0,3, −0,6); en kısa rota yaklaşık 2,5 m ve iki dönüş. Bir koşu 36–55 s sürüyor. Çarpışan yalnızca duvarlar ve tarhlar; çelik iskelet, kemer çatı, toprak zemin, kapı ve çilekler yalnızca görsel.

**Labirent:** 10 × 10 m kapalı bir alan. İçinde y = −3, 0 ve 3'te üç yatay duvar ve aralarında 2–3 m genişliğinde geçitler var. Robot (−3, −4) noktasında doğuyor, hedef (4, 4). Eski PhantomX boyutundaki robot için yapılmıştı; basılan robotla bir tur yaklaşık 4,4 dakika sürüyor. Planlayıcılar labirent için farklı parametrelerle çalıştırılmalı (`docs/01_running_simulation.md`).

## Planlayıcılar ve benchmark sistemi

Dört planlayıcı 25 Aralık'tan beri tek bir ortak iskeleti (`planner_base.py`) ve aynı ayarları kullanıyor; algoritma dosyalarında yalnızca arama var. Aşağıdaki eski CSV bu düzeltmelerden önce toplandığı için algoritmaları adil sıralamıyor.

**Ortak iskelet:** Varsayılanlar çilek serası için: 3 × 3 m harita, 0,05 m çözünürlük, 0,15 m şişirme, lidar 0,1–6 m. Hepsi ROS parametresi. Lidar ışınının ucundaki hücrenin engel puanı artıyor, geçtiği hücrelerinki azalıyor; puanı sıfırlanan hücre boş sayılıyor; harita dışındaki ölçümler atılıyor. Planlama ayrı iş parçacığında çalışıyor. Tarama eskirse, rota bulunamazsa ya da yakındaki rota yeni bir engelle kapanırsa robot duruyor. Sürüş: rotadaki en yakın noktadan 0,12 m ilerisine açı hatası 0,4 rad'dan büyükse yerinde dön, değilse ilerle.

|  | A\* | Dijkstra | D\* Lite | RRT\* |
| --- | --- | --- | --- | --- |
| Arama | 8 komşulu ızgara, octile sezgiseli | 8 komşulu ızgara, sezgisel yok | Hedeften robota, artımlı (Koenig ve Likhachev 2002) | Örnekleme, 5.000 iterasyon, adım en fazla 0,2 m (Karaman ve Frazzoli 2011) |
| Yeniden planlama aralığı | 1 s | 1 s | 1 s | 1 s |
| İleri bakış | 0,12 m | 0,12 m | 0,12 m | 0,12 m |
| Görev süresi saati | Simülasyon saati | Simülasyon saati | Simülasyon saati | Simülasyon saati |
| "Düğüm" metriği | Genişletilen hücre | Genişletilen hücre | O planlamada genişletilen hücre | Ağaçtaki düğüm sayısı |
| RViz çıktısı (TF hepsinde `world → base_footprint`) | `/planned_path` | + `/dijkstra_explored` | + `/dstar_explored` | + `/rrt_tree` |

### Eski ortak CSV'nin özeti

Eski ortak CSV (`src/hexapod_controller/eski_sonuclar/2026-06_ortak_labirent.csv`) 3.924 satır. Her satır bir yeniden planlamayı gösteriyor, görevi değil. Algoritmalar sırayla 21 blok halinde çalıştırılmış.

| Algoritma | Satır | Medyan süre (ms) | p95 süre (ms) | Medyan düğüm | Sıfır uzunluklu rota |
| --- | --- | --- | --- | --- | --- |
| A\* | 1.590 | 27,3 | 69,0 | 1.674 | 447 (%28) |
| Dijkstra | 1.368 | 13,9 | 141,9 | 198 | 681 (%50) |
| D\* Lite | 527 | 28,5 | 1.009,3 | 2.019 | 70 (%13) |
| RRT\* | 439 | 41,5 | 407,6 | 93 | 106 (%24) |

Dijkstra'nın A\*'dan hızlı görünmesi bir ölçüm hatası. Dijkstra satırlarının yarısında rota bulunamamış. Robot çevresi engelle kapandığında arama birkaç yüz düğümde tükeniyor ve bu başarısız aramalar medyanı aşağı çekiyor.

### Ölçümü bozan noktalar

1. **Farklı saatler (24 Aralık'ta düzeldi).** A\*, Dijkstra ve D\* Lite `use_sim_time` ayarlamadığı için görev süresini duvar saatiyle, RRT\* simülasyon saatiyle ölçüyordu. Gazebo gerçek zamandan yavaş çalıştığında bu iki sayı karşılaştırılamaz. Artık dördü de simülasyon saatini kullanıyor.
2. **Görev sonuçları kayboluyor (24 Aralık'ta düzeldi).** Toplam süre, gerçekte gidilen yol ve ortalama hız yalnızca terminale yazılıyordu; CSV'de deneme kimliği, zaman damgası, hedef ya da başarı bilgisi yoktu. Gidilen yol da odometri gürültüsünü topladığı için birkaç kat fazla çıkıyordu. Artık görev başına bir satır `gorev_<kullanıcı>.csv`'ye yazılıyor; gidilen yol 0,1 m adımlarla toplanıyor.
3. **Ölçülen süreye görselleştirme karışıyor (24 Aralık'ta düzeldi).** Dijkstra ve D\* Lite, keşfedilen hücreleri RViz'e gönderen mesajı kronometre açıkken kuruyordu. D\* Lite'ın 1 saniyeyi aşan p95 değeri büyük ölçüde buradan geliyor olabilir. Mesaj artık kronometre durduktan sonra kuruluyor.
4. **Düğüm sayısı fazla sayılıyordu (25 Aralık'ta düzeldi).** Heap'ten çıkan eski kopyalar atlanmadığı için aynı düğüm birkaç kez genişletilip sayılabiliyordu. Eski kopyalar artık atlanıyor.
5. **Yakın engeller görülmüyordu (serada düzeldi).** Lidar artık 0,05 m'den ölçüyor. Sera ayarlarında planlayıcılar 0,1 m'nin altını atıyor ve her planlamada robot çevresinde 0,15 m temizliyor. Labirent ayarlarında (0,6 m ve 0,3 m) sorun sürüyor: duvara 0,6 m'den fazla yaklaşan robot o duvarı haritada göremeyebilir.
6. **RRT\* basitleştirilmişti (25 Aralık'ta düzeldi).** İlk hedef temasında dönüyordu, yeniden bağlamada maliyet alt düğümlere yayılmıyordu ve `find_near_nodes` eşit mesafeli düğümlerde yanlış indeks döndürüyordu. Artık sabit sayıda iterasyon çalışıyor ve üç hata da giderildi.
7. **Tarama işleme yavaştı (25 Aralık'ta düzeldi).** Her taramada Python döngüsüyle binlerce hücre yazılıyordu (labirentte yaklaşık 43.000). Tarama artık numpy ile işleniyor.

`odom_brute_force.py` ayrı bir durumda. Hedefi (10, 0), yani labirentin dışında. Hedefe vardığında dur komutu göndermiyor, bu yüzden `walker.py` son komutla yürümeye devam ediyor.

## Geliştirme geçmişi ve iş akışı

Repo 9 Mart 2026'da açıldı ve main dalında 43 commit içeriyor. Algoritma kodunun büyük kısmı 25 Haziran 2026'daki tek bir commit'le geldi. Proje Haziran'dan Aralık'a kadar yaklaşık 5,5 ay durdu. 7–8 Aralık 2026'da kurulum, dokümantasyon ve iş akışı düzenlendi. 9 Aralık'ta proje notları ve CLAUDE.md eklendi; 14–15 Aralık'ta robot modeli basılan gövdeye geçti; 15–16 Aralık'ta yürüyüş yeniden yazıldı ve çilek serası parkuru eklendi.

| Tarih | Kişi | Ne oldu |
| --- | --- | --- |
| 16 Ara 2026 | seliimaydin | PR #7: robot ölçeğinde çilek serası varsayılan parkur oldu; planlayıcıların harita ve hedef ayarları ROS parametresi oldu; lidar en yakın ölçüm 0,05 m |
| 15 Ara 2026 | seliimaydin | PR #6: walker.py ters kinematikli tripod yürüyüş olarak baştan yazıldı; hesap ROS’tan bağımsız gait\_core.py’de, 6 pytest ile |
| 15 Ara 2026 | omertozlu, seliimaydin | PR #5: mwilmar gövde modeli, servo gibi sürülen eklemler (JointTrajectoryController, efor arayüzü), walker.py JointTrajectory yayınlıyor. Ardından proje notları güncellendi |
| 9 Ara 2026 | seliimaydin | PR #4: CLAUDE.md eklendi. Dört planlayıcıdaki ortak kodun her değişikliğe hep birlikte güncellenmesi kural oldu |
| 9 Ara 2026 | seliimaydin | PR #3: Serena proje ayarları ve proje notları (.serena/memories) |
| 8 Ara 2026 | seliimaydin | PR #2: GitHub birlikte çalışma rehberi eklendi, dal koruma bölümü çıkarıldı |
| 8 Ara 2026 | seliimaydin | Planlayıcılar kişiye özel CSV'ye yazmaya başladı. Dijkstra ve D\* Lite keşfedilen hücreleri RViz'e gönderiyor. Docker yerine distrobox geldi |
| 7 Ara 2026 | Selim Aydın | omertozlu'nun Haziran çalışması PR #1 ile birleştirildi |
| 25 Haz 2026 | omertozlu | "25\_06" commit'i: Dijkstra ve D\* Lite eklendi, A\* ve RRT\* güncellendi, 1.580 satırlık CSV geldi |
| 7 Haz 2026 | HarunBerke | D\* Lite ve Dijkstra akış şemaları, `x1–x3.md` (7 commit) |
| 23 Nis 2026 | HarunBerke | A\*, RRT\* ve walker için Mermaid akış şemaları (8 commit) |
| 9 Mar 2026 | seliimaydin, HarunBerke | Repo açıldı. V02'nin ilk push'u: 104 dosya, Otonom Sistemler dersi için |

**Katkıcılar:** HarunBerke 19, seliimaydin 12 (+6 "Selim Aydın" adıyla merge), omertozlu 2 commit. HarunBerke'nin commit'lerinin hepsi dokümantasyon. Kodun neredeyse tamamı seliimaydin ve omertozlu'dan geliyor.

**İş akışı:** `docs/02_github_workflow.md` kuralları net koyuyor: `main`'e doğrudan push yok, her iş bir dalda (`feat/`, `fix/`, `docs/`, `exp/`, `chore/`) yapılıp PR ile alınıyor, commit mesajları İngilizce Conventional Commits. Bu kurallar 8 Aralık'tan beri uygulanıyor; PR #2'den #5'e kadar her değişiklik dal + PR ile girdi. Önceki commit'ler ("25\_06", "Add files via upload") ne değiştiğini anlatmıyor. Uzak sunucuda hâlâ birleştirilmiş `docs/remove-branch-protection` dalı duruyor.

**Dokümantasyon:** Kurulum (`00`), simülasyonu çalıştırma (`01`) ve GitHub akışı (`02`) rehberleri güncel ve iyi yazılmış. 5 Mermaid akış şeması kodu tarif ediyor; adlarında yazım hataları var (`RRTstartFlwochart.md`, `dijkstrflowchart.md`). `x1.md` (kamera tabanlı nesne algılama), `x2.md` ve `x3.md` (çilek görüntüleriyle hastalık sınıflandırma) bu repodaki hiçbir kodu tarif etmiyor.

## Kod kalitesi ve teknik borç

Simülasyon yolu yeni modelle de çalışıyor, ama CI olmaması her değişikliği riskli kılıyor. Gerçek robot tarafı ise şu haliyle çalışmaz. Tablo önem sırasına göre dizildi.

| Önem | Sorun | Yer | Etki |
| --- | --- | --- | --- |
| Yüksek | `NUMBER_OF_LEGS` üç sınıfta, `COXA_TO_CENTER_X/Y` iki sınıfta aynı düğüme declare ediliyor | `control.cpp:15`, `gait.cpp:17`, `ik.cpp:19` | `ParameterAlreadyDeclaredException`: gerçek robot düğümü açılışta çöker |
| Yüksek | `MASTER_LOOP_RATE` ve `BODY_MAX_PITCH/YAW` gibi alanlar hiç okunmuyor | `include/control.h:48`, `hexapod_controller.cpp` | Döngü hızı tanımsız bir değerle başlar |
| Yüksek | C++ servo sürücüsü Dynamixel SDK ile yazılmış; IK parametreleri eski bacak ölçülerinde | servo\_driver.cpp, hexapod\_description/params/hexapod.yaml | Basılan robotun MG90S servolarını süremez; IK yanlış ayak konumu hesaplar |
| Orta | Planlayıcılar paket olarak kurulmuyor, `python3 dosya.py` ile çalışıyor. CSV çalışma dizinine yazılıyor | `CMakeLists.txt`, planlayıcılar | `ros2 run` kullanılamıyor; yanlış klasörden çalıştırınca sonuç başka yere gidiyor |
| Orta | Başlatma betiği sabit `sleep` (toplam 12 s) ile bekliyor, `pkill -9 robot_state_publisher` çalıştırıyor, NVIDIA değişkenlerini her makinede zorla ayarlıyor | `start_golem.sh` | Yavaş makinede yarış durumu; NVIDIA olmayan makinede `gzclient` sorunu çıkabilir. NVIDIA sürücüsü yüklü değilse ya da konteyner eski sürücü kütüphaneleriyle açıksa Gazebo açılmıyor (GLX hatası) |
| Orta | Lint ve CI yok; testler elle çalıştırılıyor | Tüm repo | 71 pytest var (6 yürüyüş, 65 planlayıcı), ama biri elle çalıştırmazsa kırılan bir şey ancak simülasyonda fark ediliyor |
| Orta | Eksik ya da yanlış bağımlılık bildirimleri | `package.xml` dosyaları, `setup.py` | `nav_msgs` ve `numpy` bildirilmemiş, açıklama "ROS 2 Jazzy" diyor, `hexapod_sound` yok, `maintainer root@todo.todo` |
| Orta | hexapod\_gazebo launch dosyaları robotu 0,15–0,2 m'den doğuruyor ve duruş komutu göndermiyor | hexapod\_gazebo.launch.py, hexapod\_world.launch.py | Yeni modelde robot ayakta duramıyor; yalnızca start\_golem.sh çalışıyor |
| Düşük | `src/` altında ikili dosyalar: 2 video (4,8 MB), TF ağacı PDF'i | `src/*.mp4`, `src/*.pdf` | Repo şişiyor; kaynak klasöründe yerleri yok |
| Düşük | Kullanılmayan kod ve kopyalar: 3 ek robot modeli, `hexapod_control`, iki `verify_venv.sh` (1 satır farkla), ortak YAML ile artık uyuşmayan phantomX\_model | Çeşitli | Yeni gelen biri neyin geçerli olduğunu anlayamaz |
| Düşük | Lidar yerden \~0,45 m yüksekte; seradaki 20 cm’lik tarhları üstlerindeki görünmez 0,7 m’lik kutu sayesinde görüyor | hexapod\_model.xacro | Gerçekte alçak bir engel haritaya girmez; engel algılama simülasyonda gerçek robottan iyimser |

Olumlu yanları da var. Kurulum, distrobox ile Ubuntu 24.04'te tek betikle yapılabiliyor. Rehberler hata giderme tablolarıyla birlikte güncel. Kişiye özel CSV dosyaları git çakışmalarını önlüyor. `walker.py`'deki tripod bacak grupları kontrolcünün eklem sırasıyla doğru eşleşiyor. Yürüyüş hesabı ROS’tan bağımsız ve testli olduğu için gerçek robota taşınabilir.

## Öneriler ve sonraki adımlar

Sıra bağımlılığa göre kuruldu ve iki hat var. Simülasyon hattında (0–4) önce ölçüm düzeltilir, sonra veri toplanır, kod temizliği en sona kalır; her adım bir öncekinin sonucuna dayanıyor. Gerçek robot hattı (5) planlayıcı işlerine bağlı değil ve paralel yürür; 31 Aralık’taki özellik dondurmaya kadar ilk adımlarının bitmesi gerekiyor.

### 0. Simülasyonu doğrula (15–16 Aralık'ta yapıldı)

- `colcon build --symlink-install` hatasız bitti.
- Dört planlayıcı da yeni yürüyüşle çilek serasında hedefe vardı: A\* 37 s, Dijkstra 38 s, D\* Lite 36 s, RRT\* 46–55 s (rastgele örneklediği için koşudan koşuya değişiyor). Hiçbirinde “rota bulunamadı” uyarısı çıkmadı.
- Labirentte A\* yeni yürüyüşle hedefe vardı: yaklaşık 4,4 dakika, 266 yeniden planlama. Eski yürüyüşle 405 yeniden planlama yapmış, 62’sinde sıfır uzunlukta rota çıkmış ve hedefe varamamıştı. Hedefe varıştaki tutarsızlığın büyük kısmı eski yürüyüşten geliyordu.

### 1. Ölçümü düzelt (24 Aralık'ta yapıldı)

- Dört planlayıcı da `use_sim_time` ile çalışıyor; görev süresi ve 1 s'lik yeniden planlama aralığı simülasyon saatine göre.
- Görev başına bir satır `gorev_<kullanıcı>.csv`'ye yazılıyor. Sütunlar: deneme kimliği, zaman damgası, algoritma, hedef, başarı, toplam süre, gidilen yol, yeniden planlama sayısı, medyan planlama süresi. Hedefe varmadan Ctrl+C ile kapatılan koşu `Basari=0` olarak yazılıyor. Yeniden planlama satırları `planlama_<kullanıcı>.csv`'ye gidiyor; iki dosyayı deneme kimliği bağlıyor.
- RViz mesajı kronometre durduktan sonra kuruluyor.
- Gidilen yol 0,1 m adımlarla toplanıyor. `/odom` 50 Hz'de 1 cm gürültülü olduğu için eski yöntem birkaç kat fazla ölçüyordu; yenisi sayısal denemede gerçek mesafeden yaklaşık %1 kısa, koşudan koşuya ±%4.
- Eski formattaki CSV'ler `src/hexapod_controller/eski_sonuclar/` klasörüne taşındı.
- Karşılaştırmada dört planlayıcıyı da aynı parametrelerle çalıştır. Harita ve hedef ayarları ROS parametresi; varsayılanlar çilek serası için.
- Doğrulama (serada, birer koşu): A\* 38,5 s, Dijkstra 38,3 s, D\* Lite 36,2 s, RRT\* 96,3 s; gidilen yol 2,0–2,1 m. RRT\*'ın rotası her planlamada 0,9–4,9 m arasında değiştiği için robot sık yön değiştirdi (2. adımdaki RRT\* düzeltmesi).

### 2. Algoritma çekirdeklerini düzelt (25 Aralık'ta yapıldı)

- **A\* ve Dijkstra:** eski heap kopyaları atlanıyor, çapraz adım iki engelin köşesinden geçemiyor.
- **D\* Lite:** artımlı sürüm yazıldı. 1.000 rastgele haritada 20.000 kontrolün hepsinde rota maliyeti sıfırdan çalışan A\* ile aynı çıktı.
- **RRT\*:** sabit iterasyon, maliyeti alt ağaca yayan yeniden bağlama, bütün kenarlarda ve hedef bağlantısında çarpışma kontrolü.
- **İncelemede bulunup giderilen güvenlik sorunları:** rota bulunamayınca eski rotayla yürüme, lidar verisi olmadan yürüme, engelleri hiç unutmayan harita, planlama sürerken sürüşün durması.
- **Geliştirme sırasında çıkan iki hata:** D\* Lite anahtarlarındaki kayan nokta farkları aramayı erken durduruyordu; kenar maliyetleri tamsayı yapıldı. Robotun çevresi planlamada ve engel kontrolünde farklı ölçüldüğü için robot tarh yanında durup sürekli yeniden planlıyordu; ölçü birleştirildi ve regresyon testi eklendi.

Serada birer koşu, dördü de hedefe vardı (ileri bakış bu koşularda 0,25 m idi):

| Algoritma | Görev süresi | Medyan planlama (işlemci süresi) |
| --- | --- | --- |
| A\* | 34,5 s | 1,1 ms |
| Dijkstra | 34,6 s | 4,7 ms |
| D\* Lite | 34,6 s | 3,5 ms |
| RRT\* | 34,3 s | 593 ms |

Labirentte A\* 248 s'de hedefe vardı; diğer üçü yeni kodla labirentte denenmedi. D\* Lite'ın bu küçük haritada A\*'dan yavaş kalmasının olası nedeni, gürültülü konum yüzünden engel kenarlarındaki hücrelerin her taramada değişmesi; bu ölçülmedi.

**Bacakların tarhlara mesafesi (25 Aralık'ta ölçüldü):** `ayak_payi_olc.py`, diz ve ayakların tarhlara gerçek mesafesini Gazebo'dan hesaplıyor. İleri bakış 0,25 m iken robot köşeleri kesiyordu ve üç RRT\* koşusunun üçünde diz tarha değdi. 0,12 m'de 12 koşunun hiçbirinde temas olmadı. Üçer koşudaki en küçük diz mesafesi:

| Algoritma | İleri bakış 0,25 m | İleri bakış 0,12 m |
| --- | --- | --- |
| A\* | 1,7 cm | 1,5 cm |
| Dijkstra | 1,5 cm | 4,1 cm |
| D\* Lite | 1,8 cm | 5,0 cm |
| RRT\* | 0 (temas) | 2,3 cm |

Hedeflenen 2 cm her koşuda tutmuyor: A\* bir koşuda 1,5 cm'ye, RRT\* tablodan sonraki bir doğrulama koşusunda 1,6 cm'ye indi. Şişirme payı 0,15 m'de kaldı: 0,05 m'lik hücrelerle 0,20 m pay 0,45 m'lik geçitleri kapatıyor. Labirentte 0,12 m denenmedi, orada 0,25 m kullanılıyor.

### 3. Tekrarlı deneyleri çalıştır ve veriyi topla (25 Aralık'ta yapıldı)

Serada görev süresi dört algoritmada da neredeyse aynı çıkıyor, çünkü süreyi robotun yürüyüş hızı (en fazla 0,075 m/s) belirliyor. Bu yüzden adım üç deneye bölündü.

**Deney 1: büyüyen haritalar (25 Aralık'ta yapıldı).** `planlayici_karsilastir.py`, dört algoritmayı aynı rastgele haritalarda Gazebo'suz çalıştırıyor. Hücre 0,05 m, boyut başına 30 harita. Medyan planlama süreleri (işlemci süresi):

| Harita kenarı | A\* | Dijkstra | D\* Lite, ilk planlama | D\* Lite, robot ilerleyince | RRT\* (5.000 iterasyon) |
| --- | --- | --- | --- | --- | --- |
| 3 m | 2,5 ms | 7,3 ms | 8,6 ms | 0,5 ms | 641 ms |
| 6 m | 11 ms | 29 ms | 42 ms | 6 ms | 534 ms |
| 12 m | 44 ms | 121 ms | 139 ms | 6 ms | 403 ms |
| 24 m | 172 ms | 562 ms | 640 ms | 10 ms | 30 haritanın 27'sinde rota yok |

"Robot ilerleyince" sütununda harita yalnızca 1 cm'lik konum gürültüsü kadar değişiyor; A\* ve Dijkstra bu durumda da ilk planlama kadar sürüyor.

- A\*, Dijkstra ve D\* Lite her haritada aynı uzunlukta rota buluyor. A\* ilk planlamada en hızlısı, Dijkstra ondan yaklaşık 3 kat yavaş.
- D\* Lite'ın kazancı yeniden planlamada ve büyük haritada. Rotanın önüne yeni engel çıkınca 3 m'de A\*'dan yaklaşık 4 kat yavaş, 24 m'de yaklaşık 3 kat hızlı.
- RRT\* 3 m'de ızgara algoritmalarından yaklaşık %6 kısa rota buluyor, çünkü 8 yönle sınırlı değil. 24 m'de 0,2 m adımla 3/30, 0,8 m adımla 19/30 haritada rota buluyor; büyük haritada ayarlanması gerekiyor.

**Deney 2: kapanan geçit (25 Aralık'ta yapıldı).** Robot ana yoldayken hedef koridorunun ağzına kutu konuyor (`deney_kosusu.sh`, `engel_koy.py`). Algoritma başına 5 koşu, 20'si de hedefe vardı, tarhlara temas olmadı. Ortalama ± standart sapma:

| | A\* | Dijkstra | D\* Lite | RRT\* |
| --- | --- | --- | --- | --- |
| Görev süresi | 55,4 ± 0,2 s | 55,8 ± 0,2 s | 55,8 ± 0,3 s | 57,1 ± 0,2 s |
| Engel çıkınca planlama süresi | 1,4 ± 0,1 ms | 4,4 ± 0,6 ms | 8,2 ± 0,2 ms | 465 ± 22 ms |
| Kutu konduktan yeni rotaya | 0,24 ± 0,09 s | 0,20 ± 0,07 s | 0,20 ± 0,00 s | 0,90 ± 0,19 s |
| En küçük diz mesafesi (en kötü koşu) | 0,5 cm | 4,6 cm | 4,5 cm | 0,5 cm |

- **Bulunan ve düzeltilen hata:** harita, engelin kenarını sıyıran tek bir ışınla engeli siliyordu; robot kapalı geçide dönüp duruyordu. Artık iyi görülmüş bir engel ancak 30 tarama (3 s) boyunca boş görünürse siliniyor (`forget_scans`). Eski davranışla yapılan üç kontrol koşusunun ikisi 180 s'de hedefe varamadı, üçünde de diz tarha değdi.
- **Açık kalan:** A\* ve RRT\* bazı koşularda tarha 0,5 cm'ye kadar yaklaşıyor. Gerçek robottan önce bu pay artırılmalı.

**Deney 3: normal sera koşuları (25 Aralık'ta yapıldı).** Algoritma başına 10 koşu, her koşuda Gazebo yeniden başlatıldı. 40 koşunun 40'ı hedefe vardı, tarhlara temas olmadı. Ortalama ± standart sapma:

| | A\* | Dijkstra | D\* Lite | RRT\* |
| --- | --- | --- | --- | --- |
| Görev süresi | 35,3 ± 0,3 s | 36,0 ± 0,1 s | 36,0 ± 0,2 s | 36,2 ± 0,3 s |
| Gerçekte yürünen yol | 2,18 ± 0,02 m | 2,23 ± 0,01 m | 2,23 ± 0,01 m | 2,19 ± 0,01 m |
| Medyan planlama | 0,51 ± 0,02 ms | 1,68 ± 0,09 ms | 0,82 ± 0,05 ms | 504 ± 13 ms |
| Koşudaki en uzun planlama | 0,9 ± 0,2 ms | 4,6 ± 1,1 ms | 7,6 ± 1,2 ms | 676 ± 12 ms |
| En küçük diz mesafesi | 2,9 ± 0,9 cm | 5,1 ± 0,2 cm | 5,1 ± 0,2 cm | 3,3 ± 0,6 cm |
| En küçük diz mesafesi, en kötü koşu | 0,8 cm | 4,7 cm | 4,6 cm | 1,9 cm |

Dijkstra ve D\* Lite'ın tarhlardan daha uzak geçmesi algoritma üstünlüğü sayılmamalı: üç ızgara algoritması aynı uzunlukta rota arıyor ve büyük olasılıkla eşit rotalar arasından farklısını seçiyor.

**Üç deneyin ortak sonucu:**

- Bu boyuttaki bir serada algoritma seçimi görev süresini neredeyse değiştirmiyor (en çok 0,9 s fark).
- **A\*** bu sera için en uygunu: planlaması en hızlı, kodu basit. Zayıf yanı tarhlara yakın geçmesi.
- **D\* Lite** büyük alanda öne geçiyor: robot ilerlerken yeniden planlaması 24 m'lik haritada A\*'dan yaklaşık 15 kat hızlı.
- **Dijkstra** A\* ile aynı uzunlukta rotayı yaklaşık 3 kat sürede buluyor; karşılaştırma tabanı olarak yararlı.
- **RRT\*** bu iş için uygun değil: planlaması yaklaşık 1.000 kat uzun, görev süresinde kazancı yok.

Deneylerin sınırı: 1. deneydeki haritalar rastgele, gerçek bir seranın düzeninde değil. Süreler Python koduna ait; başka bir dilde ya da işlemcide değişir. Labirent bu deneylere girmedi.

Ham sonuçlar `src/hexapod_controller/sonuclar/` klasöründe.

### 4. Kodu toparla (veri toplandıktan sonra)

Çalışan bir sistemi veri toplanmadan yeniden yapılandırmak risk taşıyor; bu yüzden bu adım sonra geliyor.

- Ortak iskelet `planner_base.py` dosyasına taşındı (2. adımda yapıldı).
- Planlayıcıları paket olarak kur ve tek bir launch dosyasıyla Gazebo + walker + planlayıcıyı başlat (`planner:=astar` gibi bir argümanla). Launch dosyası robotu alçaktan doğurup duruş komutunu göndermeli. Bu, `start_golem.sh`'deki sabit beklemeleri ve `hexapod_gazebo` launch dosyalarının ayakta duramama sorununu birlikte kapatır.
- Kullanılmayan dosyaları sil ya da `legacy/` altına taşı: `hexapod_control`, `hexapod_bringup`, `hexapod_navigation`, ek robot modelleri (`phantomX_model` dahil), x1–x3.md, videolar, ikinci `verify_venv.sh`.
- C++ yürüyüş/IK/servo düğümünü (hexapod\_controller\_node) de legacy/ altına taşı. Gerçek robot planında yürüyüş ve IK mikrodenetleyicide çalışacak; bu düğüm artık o yolun üstünde değil. Parametre çakışması ve Dynamixel sürücüsü sorunları onunla birlikte kapanır.
- `package.xml` bağımlılıklarını ve açıklamalarını düzelt. Uzak sunucudaki birleşmiş `docs/remove-branch-protection` dalını sil.
- GitHub Actions'ta `colcon build` ve `pytest` çalışsın. 71 pytest zaten var (`src/hexapod_controller/test/`); eksik olan yalnızca CI.

### 5. Gerçek robot (basılan mwilmar gövdesi, MG90S servolar; 0–4’e paralel)

1. **Servo kalibrasyon tablosu:** her eklemin sıfır noktası (1500 µs’deki açı), yönü ve min–max açısı. Bacaklar monte edilince çıkarılır. Ardından `gait_core.py`'deki eklem sınırları bu tabloya göre güncellenir; şu anki sınırlar model değeri.
2. **Mikrodenetleyici seçimi:** ESP32 ya da STM32H723ZG Nucleo; servolar doğrudan mı sürülecek, PCA9685 ile mi.
3. **`gait_core.py`’yi C/C++’a taşı (50 Hz):** ölçüt, 1.000 noktada FK(IK(p)) hatası < 0,5 mm ve hiçbir açı NaN çıkmaması; açılar sınırlara kırpılır. Python testleri referans olarak kullanılır.
4. **Dizüstü → robot bağlantısı:** `/cmd_vel` UDP ile gönderilsin (ileride micro-ROS). 300 ms komut gelmezse robot dursun; simülasyondaki `walker.py` aynı kuralı 0,3 s ile uyguluyor.
5. **Konum ve engel algılama:** gerçek robotta lidar ve kusursuz konum yok, oysa planlayıcılar `/scan` ve gerçek konuma dayanıyor. Konum için odometri ve IMU, engel için gerekirse ucuz bir mesafe sensörü planla. Simülasyondaki tarhların görünmez kutusu bu sensör seçilince gerçekçi hale getirilmeli. `planner_base.py`'de konum (`on_pose`) ve engeller (`integrate_rays`) tek noktadan giriyor; kamera ya da SLAM'e geçişte yalnızca bu girişleri besleyen kod değişir.

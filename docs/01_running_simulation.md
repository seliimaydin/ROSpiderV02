# 🕷️ ROSpider: Simülasyonu Çalıştırma

Bu rehber, robotu Gazebo'da başlatıp bir yol planlama algoritmasıyla yürütmeyi anlatır.

> Kurulumu henüz yapmadıysanız önce [00_getting_started.md](00_getting_started.md) dosyasındaki adımları tamamlayın.

---

## Sistem nasıl çalışıyor

Robotu yürütmek için **3 parçanın aynı anda** çalışması gerekir:

```
 planner (ör. astar_planner.py) ──/cmd_vel──► walker.py ──eklem komutları──► Gazebo (robot)
        ▲                                                                         │
        └──────────────────── /odom (konum) + /scan (lidar) ──────────────────────┘
```

| Parça | Görevi |
|---|---|
| **Gazebo** (`start_golem.sh`) | Çilek serası parkurunu (ya da labirenti) ve robotu açar, eklem kontrolcülerini yükler, konum (`/odom`) ve lidar (`/scan`) verisi yayınlar. |
| **`walker.py`** | `/cmd_vel` hız komutunu 18 bacak eklemi için açı komutlarına çevirir. **Bu çalışmazsa robot hareket etmez.** |
| **Planner** | Konumu ve lidarı okur, hedefe giden yolu planlar, `/cmd_vel` ile "ileri git / dön" komutları gönderir. Dört planner'ın ortak kısmı (harita, güvenlik, sürüş, kayıt) `planner_base.py`'dedir; algoritma dosyalarında yalnızca arama vardır. |

Üçü tek komutla birlikte başlar. İsterseniz her birini ayrı terminalde de başlatabilirsiniz.

---

## Her terminalde yapılacaklar

Her yeni terminal boş başlar. Hangi parçayı çalıştıracak olursanız olun, önce şu adımlar yapılır:

```bash
distrobox enter rospider                          # 1. Humble'ın kurulu olduğu 22.04 ortamına gir
cd ~/Desktop/rospider_25062026/ROSpiderV02        # 2. Proje klasörüne git (kendi yolunuzu yazın)
source install/setup.bash                         # 3. Projenin derlenmiş paketlerini terminale tanıt
```

* **1. adım atlanırsa** ROS komutları bulunamaz, çünkü Humble yalnızca container içinde kurulu.
* **3. adım atlanırsa** projenin paketleri (robot modeli, mesajlar vb.) bulunamaz.
* Ubuntu 22.04'e doğrudan kurulum yaptıysanız 1. adımı atlayın.

> Kodda değişiklik yaptıysanız (özellikle C++, xacro, launch veya config dosyalarında), çalıştırmadan önce container içinde `colcon build --symlink-install` ve ardından `source install/setup.bash` komutlarını çalıştırın. Python planner dosyaları doğrudan çalıştırıldığı için onlarda derleme gerekmez.

---

## Tek komutla başlatma

```bash
ros2 launch hexapod_controller sim.launch.py planner:=astar
```

Gazebo açılır, robot ayağa kalkar, walker ve planner kendiliğinden başlar (yaklaşık 10 saniye). Komutu hangi klasörden çalıştırdığınız fark etmez; CSV'ler `src/hexapod_controller/` klasörüne yazılır.

| Argüman | Değerler | Varsayılan |
|---|---|---|
| `planner` | `astar`, `dijkstra`, `dlite`, `rrtstar`, `none` | `astar` |
| `world` | `greenhouse`, `maze` (labirent parametreleri kendiliğinden verilir) | `greenhouse` |
| `gui` | `true`, `false` (`false`: pencere açılmaz, daha hafiftir) | `true` |

* **Durdurma:** `Ctrl+C` ya da Gazebo penceresini kapatmak her şeyi kapatır.
* **Yeni deneme:** Aynı komutu yeniden çalıştırın; robot başlangıç noktasından başlar.
* **Planner'a özel parametre vermek için** simülasyonu `planner:=none` ile başlatın, planner'ı ikinci bir terminalde Terminal 3'teki gibi elle çalıştırın.
* `sim.launch.py` ya da `Package 'hexapod_controller' not found` hatası alırsanız bir kez `colcon build --symlink-install` ve `source install/setup.bash` çalıştırın.

### Açılış sırası

`sim.launch.py` adımları sabit süre bekleyerek değil, bir önceki adım bitince başlatır:

1. Eski bir Gazebo açık mı diye bakar; açıksa durur ve nasıl kapatılacağını yazar.
2. Gazebo'yu seçilen dünyayla, robot modelini yayınlayan `robot_state_publisher`'ı ve robotu yerleştiren betiği başlatır.
3. Robot yerleşince Gazebo penceresini açar (`gui:=true` ise) ve eklem kontrolcülerini sırayla yükler: `joint_state_broadcaster`, sonra `hexapod_joint_group_controller`.
4. Robotu ayağa kaldırır. Servolar torksuz başladığı için robot bu ana kadar çökük durur. Hareket 1 saniye sürer, launch 2 saniye bekler; tek sabit bekleme budur.
5. `walker.py` ve planner'ı başlatır. Planner ilk lidar taramasını alınca rota çizer ve robot yürür.

2–4. adımlardan biri hata verirse launch hatayı yazar ve her şeyi kapatır.

---

## Ayrı terminallerde başlatma

Parçaları tek tek görmek ya da birini yeniden başlatmak istediğinizde kullanın.

### Terminal 1: Gazebo

```bash
distrobox enter rospider
cd ~/Desktop/rospider_25062026/ROSpiderV02
source install/setup.bash
./src/hexapod_controller/scripts/start_golem.sh
```

Varsayılan parkur çilek serasıdır. Eski labirenti açmak için: `./src/hexapod_controller/scripts/start_golem.sh maze`.

Gazebo penceresi açılıp parkur ve robot göründükten sonra, terminalde **"Kontrolcüler yükleniyor"** yazısının geçtiğini görün, sonra 2. terminale geçin.

### Terminal 2: Yürüme (walker)

```bash
distrobox enter rospider
cd ~/Desktop/rospider_25062026/ROSpiderV02
source install/setup.bash
python3 src/hexapod_controller/walker.py
```

Bu terminal çalışır durumda kalmalı. Planner komut gönderene kadar robot hareket etmez, bu normal.

#### Yürüyüş nasıl çalışıyor

Yürüyüş iki dosyadan oluşur:

* **`gait_core.py`**: Yürüyüşün kendisi. Ters kinematik (ayak ucunu istenen noktaya götüren servo açıları) ve tripod yürüyüş (üç ayak yerde gövdeyi iterken diğer üçü ~2 cm kalkıp öne taşınır). İçinde ROS yok. Robottaki mikrodenetleyici yazılımı bu dosyadan C/C++'a çevrilecek; bu yüzden sade tutulur (yalnızca `math`, numpy ve sınıf yok). Bacak ölçüleri basılan robottan ölçülmüştür.
* **`walker.py`**: ROS ile `gait_core` arasındaki aracı. `/cmd_vel` komutunu okur, saniyede 50 kez `gait_core`'dan 18 eklem açısını alıp Gazebo'ya gönderir. 0,3 saniye komut gelmezse robot durur. Gerçek robotta bu işi mikrodenetleyici yapacak.

Yürüyüş parametreleri komut satırından değiştirilebilir:

| Parametre | Varsayılan | Denenecek aralık | Anlamı |
|---|---|---|---|
| `step_length` | 0.03 m | 0.02–0.04 | Bir adımda ayağın gittiği en uzun mesafe |
| `step_height` | 0.02 m | 0.015–0.025 | Ayağın kalkma yüksekliği |
| `period` | 0.8 s | 0.6–1.2 | Bir tam yürüyüş çevrimi |
| `body_height` | 0.045 m | | Gövde altının yerden yüksekliği |
| `foot_reach` | 0.065 m | | Ayağın coxa ekseninden yatay uzaklığı |

```bash
python3 src/hexapod_controller/walker.py --ros-args -p period:=1.0 -p step_height:=0.025
```

Varsayılan değerlerle robot en fazla **0,075 m/s** ileri gider ve **0,50 rad/s** döner. Planner'ın gönderdiği daha büyük komutlar bu sınıra indirilir. Açılışta walker bu değerleri terminale yazar.

`gait_core.py` değişirse Gazebo açmadan testleri çalıştırın (birkaç saniye sürer):

```bash
python3 -m pytest src/hexapod_controller/test
```

GitHub da her PR'da tüm paketleri derler ve bu testleri çalıştırır; sonuç PR sayfasında yeşil tik ya da kırmızı çarpı olarak görünür (ayarı: `.github/workflows/ci.yml`). Gazebo'yu açmaz, bu yüzden robotun yürüyüşünü yine simülasyonda deneyin.

### Terminal 3: Planner

```bash
distrobox enter rospider
cd ~/Desktop/rospider_25062026/ROSpiderV02/src/hexapod_controller
source ../../install/setup.bash
python3 astar_planner.py
```

> **Neden `hexapod_controller` klasörüne gidiyoruz?** Planner'lar sonuçları **bulunduğunuz klasördeki** kişiye özel CSV dosyalarına ekler. Bu klasörden çalıştırınca sonuçlar repo'daki dosyalarınıza eklenir. Başka bir klasörden çalıştırırsanız orada yeni CSV dosyaları oluşur.

### Sonuç dosyaları (kişiye özel CSV)

Her kişi sonuçlarını kendi dosyalarına yazar. Böylece iki kişi aynı dosyaya satır ekleyip git'te çakışma yaşamaz. İki dosya vardır:

* `gorev_<kullanıcı>.csv`: **görev başına bir satır**. Algoritmaları karşılaştırırken bu dosyayı kullanın. Sütunlar: `Deneme_ID`, `Zaman_Damgasi`, `Algoritma`, `Hedef_X`, `Hedef_Y`, `Basari` (1 = hedefe vardı, 0 = hedefe varmadan Ctrl+C ile kapatıldı), `Toplam_Sure_s`, `Gidilen_Yol_m`, `Yeniden_Planlama` (sayı), `Medyan_Planlama_ms`. Planlayıcı başladığında robot zaten hedefteyse satır yazılmaz ve uyarı verilir; her koşudan önce Gazebo'yu yeniden başlatın.
* `planlama_<kullanıcı>.csv`: her yeniden planlamada (saniyede bir) bir satır: `Deneme_ID`, `Algoritma`, `Hesaplama_Suresi_ms`, `Ziyaret_Edilen_Dugum`, `Yol_Uzunlugu_m`. `Deneme_ID` iki dosyada aynıdır, bir görevin planlamalarını bununla bulursunuz.

Ölçümle ilgili notlar:

* Görev süresi **simülasyon saatiyle** ölçülür (`use_sim_time`). Gazebo gerçek zamandan yavaş çalışsa da sonuçlar karşılaştırılabilir.
* `Hesaplama_Suresi_ms` yalnızca aramayı ölçer ve planlama iş parçacığının **işlemci süresidir** (`time.thread_time`). Planlama ayrı bir iş parçacığında çalışır (robot bu sırada sürülmeye devam eder); diğer iş parçacığının araları ve RViz'e gönderilen görselleştirme mesajları süreye karışmaz. Hiçbir algoritmaya süre sınırı konmaz: algoritma ne kadar sürüyorsa o ölçülür.
* `Ziyaret_Edilen_Dugum`: A\*, Dijkstra ve D\* Lite için o planlamada genişletilen hücre sayısı (D\* Lite harita değişmediyse 0'a yakın olabilir, çünkü önceki aramayı onarır); RRT\* için ağaçtaki düğüm sayısı.
* `Gidilen_Yol_m`: `/odom` gürültülü olduğu için konum her 0,1 m'de bir toplanır. Sonuç gerçek mesafeden yaklaşık %1 kısa çıkar, koşudan koşuya ±%4 değişir.
* Bir koşuyu hedefe varmadan bitirmek isterseniz planner'ı **Ctrl+C** (SIGINT) ya da `kill` (SIGTERM) ile kapatın; `Basari=0` satırı yazılır. `kill -9` ile kapatılırsa satır yazılmaz.

Diğer kurallar:

* `<kullanıcı>` otomatik olarak Linux kullanıcı adınızdır (`echo $USER`). Örnek: `gorev_selim.csv`.
* Farklı bir ad kullanmak isterseniz planner'ı çalıştırmadan önce şunu yazın: `export ROSPIDER_USER=omer`
* Eski formattaki sonuçlar `src/hexapod_controller/eski_sonuclar/` klasöründe arşiv olarak durur (ne olduklarını oradaki README anlatır). Planner'lar artık bu dosyalara yazmaz; eski ölçümler duvar saatiyle alındığı için yenileriyle karıştırmayın.
* Başkasının CSV dosyasını düzenlemeyin, yalnızca kendi dosyanızı commit'leyin.

---

## Beklenen sonuç

* Robot çilek serasında sol kenar koridordaki **(-0.9, 0.75)** noktasından başlar, ana yoldan geçip alt bloktaki 2. ve 3. tarh sırasının arasındaki **(0.3, -0.6)** hedefine yürür (en kısa rota yaklaşık 2.5 m, iki dönüş). Sera 2.25 × 2.85 m; altı tarhın hiçbiri duvara değmez, her tarhın çevresinde 0.45 m yol vardır. Tarhlar 20 cm görünür ama lidar yukarıda olduğu için üstlerinde 0.7 m yüksekliğinde görünmez bir çarpışma kutusu vardır.
* Hedefe 0.1 m yaklaşınca durur, Terminal 3'e sonuçları (süre, mesafe vb.) yazar ve `gorev_<kullanıcı>.csv` dosyasına bir satır ekler.

**Planner'ın güvenlik kuralları** (dördünde aynı):

* İlk lidar taraması gelmeden planlamaz ve robotu yürütmez. Tarama `sensor_timeout` (0.5 s) süresince gelmezse robot durur.
* Rota bulunamazsa robot durur ve her `replan_interval` (1 s) yeniden dener. Eski rotayla yürümeye devam etmez.
* Yürüdüğü rotada, rota çizildiğinde boş olan bir hücre sonradan dolarsa hemen yeniden planlanır; o engel `block_stop_distance` (0.5 m) mesafeden yakınsa robot yeni rota gelene kadar durur.
* Harita unutabilir: lidar ışınının geçtiği hücreler boşaltılır, yalnızca ışının ucu engel olur. Harita dışına düşen ölçümler atılır.

---

## Diğer algoritmalar

Tüm planner'lar aynı şekilde çalışır. Terminal 3'te dosya adını değiştirmeniz yeterli. Gazebo'yu ve walker'ı yeniden başlatmanız gerekmez, ama robotu başlangıç noktasına döndürmek için Gazebo'yu yeniden başlatmanız gerekir (aşağıya bakın).

| Dosya | Algoritma | CSV'ye yazar mı? |
|---|---|---|
| `astar_planner.py` | A* | ✅ |
| `dijkstra_planner.py` | Dijkstra | ✅ |
| `dlite_planner.py` | D* Lite | ✅ |
| `rrtstar_planner.py` | RRT* | ✅ |
| `odom_brute_force.py` | Basit yöntem | ❌ |

**Hedefi ve harita ayarlarını değiştirmek için** kodu değiştirmeyin, ROS parametresi verin. Algoritmaları karşılaştıracaksanız hepsinde aynı değerleri kullanın.

| Parametre | Varsayılan (sera) | Labirent için | Anlamı |
|---|---|---|---|
| `goal_x`, `goal_y` | 0.3, -0.6 | 4.0, 4.0 | Hedef noktası (m) |
| `map_size` | 3.0 | 20.0 | Haritanın kenar uzunluğu (m) |
| `resolution` | 0.05 | 0.1 | Harita hücresi (m) |
| `inflation` | 0.15 | 0.5 | Engellerin büyütüldüğü mesafe (m) |
| `min_scan_range` | 0.1 | 0.6 | Bundan yakın lidar noktaları yok sayılır (m) |
| `clear_radius` | 0.15 | 0.3 | Her planlamada robot çevresinde temizlenen alan (m) |
| `goal_tolerance` | 0.1 | 0.4 | Hedefe bu kadar yaklaşınca varılmış sayılır (m) |
| `max_view_dist` | 6.0 | 6.0 | Lidar ölçümlerinin kullanıldığı en uzak mesafe (m) |
| `forget_scans` | 30 | 30 | İyi görülmüş bir engelin haritadan silinmesi için içinden boş geçilmesi gereken tarama sayısı (10 Hz lidarda 3 s). 1 yapılırsa tek ışın engeli siler ve robot kapalı bir geçide dönüp durabilir |
| `replan_interval` | 1.0 | 1.0 | Düzenli yeniden planlama aralığı (s, simülasyon saati) |
| `lookahead` | 0.12 | 0.25 | Robotun rotada en yakın noktasından bu kadar ilerideki nokta hedeflenir (m). Büyüdükçe robot köşeleri keser; serada 0.25 ile dizi tarha değdi |
| `sensor_timeout` | 0.5 | 0.5 | Lidar bu süre gelmezse robot durur (s) |
| `block_stop_distance` | 0.5 | 0.5 | Rotadaki yeni engel bundan yakınsa robot durur (m) |
| `publish_odom_tf` | true | true | `/odom`'dan `world → base_footprint` TF'ini yayınlar (RViz için). Gerçek robotta odometri kaynağı yayınlıyorsa `false` |

RRT\*'a özel parametreler:

| Parametre | Varsayılan | Anlamı |
|---|---|---|
| `rrt_iterations` | 5000 | Her planlamadaki iterasyon sayısı (ilk temasta durmaz). Serada ölçüldü: 5000'de rota 2.15–2.20 m, 8000'e göre yalnızca %0.6 uzun |
| `rrt_step` | 0.2 | Ağacın bir adımda en fazla uzadığı mesafe (η, m) |
| `rrt_goal_bias` | 0.05 | Örneklerin hedef noktası olma olasılığı (OMPL varsayılanı) |
| `seed` | -1 | Rastgelelik tohumu; -1 her koşuda farklı, ≥ 0 tekrarlanabilir |

Labirent seradan yaklaşık 45 kat geniş olduğu için RRT\* orada daha fazla iterasyon ister (`rrt_iterations` ve `rrt_step` artırılmalı). Labirent için uygun değerler henüz ölçülmedi.

Labirentte çalıştırmak için (değerleri ondalıklı yazın, `4` değil `4.0`):

```bash
python3 astar_planner.py --ros-args -p map_size:=20.0 -p resolution:=0.1 -p inflation:=0.5 -p min_scan_range:=0.6 -p clear_radius:=0.3 -p goal_tolerance:=0.4 -p goal_x:=4.0 -p goal_y:=4.0 -p lookahead:=0.25
```

---

## Durdurma ve yeniden başlatma

Tek komutla başlattıysanız yukarıdaki notlar yeterlidir. Ayrı terminaller için:

* **Durdurma:** Her terminalde `Ctrl+C` yapın.
* **Yeni bir deneme (robotu başa almak):** Terminal 1'de `Ctrl+C` yapıp `start_golem.sh`'yi (aynı parkur argümanıyla) tekrar çalıştırın. Betik açık kalan eski Gazebo süreçlerini kendisi kapatır. Ardından Terminal 2 ve 3'ü yeniden başlatın.
* **Container'dan çıkmak:** `exit` yazın.

---

## ⚠️ Dikkat

* **`hexapod_controller_node` (C++ düğümü) gerçek robotun servo motorları içindir.** Simülasyonda çalıştırmayın. `walker.py` ile aynı anda çalışırsa ikisi birbiriyle çakışır.
* **İkiniz aynı Wi-Fi ağındaysanız**, birbirinizin simülasyonunu etkilememek için her terminalde farklı bir domain kullanın. Örneğin bir kişi `export ROS_DOMAIN_ID=11`, diğeri `export ROS_DOMAIN_ID=22`. Bunu `source` adımından sonra her terminalde yapın ya da `~/.bashrc` dosyasındaki container bloğuna ekleyin.

---

## 🛑 Hata giderme

| Belirti | Olası sebep / çözüm |
|---|---|
| `ros2: command not found` | `distrobox enter rospider` yapılmamış. |
| `Package 'hexapod_...' not found` | `source install/setup.bash` yapılmamış ya da proje derlenmemiş (`colcon build --symlink-install`). |
| Robot yerinde duruyor | `walker.py` (Terminal 2) çalışmıyor. Container içinde `ros2 topic echo /cmd_vel` ile planner'ın komut gönderip göndermediğine bakın. |
| Planner hiçbir şey yapmıyor | Gazebo tam açılmadan planner başlatılmış olabilir. Kontrol için `ros2 topic list` çıktısında `/odom` ve `/scan` görünmeli. |
| `Eski bir Gazebo hâlâ açık` ya da `Robot spawn edilemedi` | Eski Gazebo süreci asılı kalmış olabilir. `pkill -9 gzserver; pkill -9 gzclient` komutunu çalıştırıp tekrar deneyin. |
| Gazebo çok yavaş | Container içinde `glxinfo -B \| grep renderer` komutunun ekran kartını gösterdiğini kontrol edin ([00_getting_started.md](00_getting_started.md), hata giderme 5). |

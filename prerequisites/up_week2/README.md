# up_week2: Under Pressure AUV Team, 2. Hafta

Hareket eden kırmızı bir hedefin Gazebo kamera görüntüsünden **klasik görüntü işleme** (HSV eşikleme, morfoloji, kontur) ile tespit edilmesi, sonuçların ROS 2 topic'lerine aktarılması ve tespit başarımının hedefin bilinen konumuna göre ölçülmesi. Çalışma 1. haftanın (`up_week1`) üzerine kuruludur ve onun launch dosyasını **dahil eder**.

| Sahnenin genel görünümü | Debug görüntüsü (`/vision/debug_image`) |
|---|---|
| ![Sahne](docs/img/sahne_genel.png) | ![Debug görüntüsü](docs/img/debug_tespit.png) |

## Sürümler ve ortam

| Bileşen | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 22.04 LTS (Windows 11 üzerinde WSL2) |
| ROS 2 | Humble |
| Gazebo | Fortress (ignition-gazebo 6.18) |
| ros_gz_bridge / ros_gz_interfaces | 0.244.x |
| OpenCV | 4.5.4 (python3-opencv) |
| vision_msgs | 4.1.x |
| Dil | Python 3.10 |

## Bağımlılıklar

Hepsi `package.xml` içinde tanımlı: `up_week1`, `rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `vision_msgs`, `rcl_interfaces`, `builtin_interfaces`, `ros_gz_interfaces`, `ros_gz_bridge`, `ros_gz_sim`, `cv_bridge`, `python3-opencv`, `python3-numpy`, `python3-yaml`, `launch`, `launch_ros`, `ament_index_python`, `rqt_image_view`.

```bash
sudo apt install ros-humble-ros-gz ros-humble-vision-msgs ros-humble-cv-bridge \
                 ros-humble-rqt-image-view python3-opencv python3-yaml
# veya: rosdep install --from-paths src --ignore-src -y
```

## Derleme (başka bir bilgisayarda)

`up_week1` ve `up_week2` aynı çalışma alanında olmalıdır. Not: `up_week2`, 1. haftanın launch dosyasına eklenen `world` argümanını kullanır; `up_week1` deposunun bu argümanı içeren sürümü gerekir.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Muhammed-Said-Eruslu/Under_Pressure_Hafta_1.git up_week1
git clone https://github.com/Muhammed-Said-Eruslu/Under_Pressure_Hafta_2.git up_week2
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select up_week1 up_week2
source install/setup.bash
```

Hiçbir dosyada bilgisayara özgü yol yoktur; tüm dosyalar `get_package_share_directory` ile bulunur.

## Çalıştırma

```bash
# Her şey tek komutla: Gazebo + köprüler + 1. hafta düğümleri + target_mover + red_target_detector
ros2 launch up_week2 week2.launch.py

# Loş ışık (otomatik olarak config/detector_dim.yaml seçilir)
ros2 launch up_week2 week2.launch.py lighting:=dim

# Hedef sabit (hareket kapalı)
ros2 launch up_week2 week2.launch.py use_mover:=false

# Başka parametre dosyası
ros2 launch up_week2 week2.launch.py params_file:=/tam/yol/benim.yaml

# Görüntüleme (ayrı terminal)
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

| Launch argümanı | Varsayılan | Anlamı |
|---|---|---|
| `lighting` | `normal` | `normal` veya `dim` (ışıklar yarı şiddette) |
| `use_mover` | `true` | Hedefin yol boyunca hareketi |
| `params_file` | boş | Detektör parametreleri. Boşsa `detector.yaml` (normal) / `detector_dim.yaml` (loş) |
| `path_file` | boş | Hedef yolu. Boşsa `config/target_path.yaml` |
| `gui` | `true` | Gazebo arayüzü |
| `underwater` | `false` | 1. haftanın su altı efekti (ek render yükü getirdiği için kapalı) |

### Başarım ölçümü

Sistem `use_mover:=true` ile çalışırken ayrı terminalde:

```bash
ros2 run up_week2 detection_evaluator --ros-args -p label:=normal   # veya label:=dim
```

Bir tam yol turu (47.25 s sim zamanı, en az 100 kare) sonunda tabloyu terminale basar, `eval_results/eval_<label>.md` (özet) ve `.csv` (kare kare kayıt) dosyalarını yazar.

## Dosyalar

| Dosya | Görevi |
|---|---|
| `launch/week2.launch.py` | Tek başlatma dosyası. `up_week1/week1.launch.py`'ı dahil eder, loş dünya dosyasını üretir |
| `worlds/test_world_w2.sdf` | Dünya (`up_test_world`), normal aydınlatma |
| `config/detector.yaml`, `config/detector_dim.yaml` | Detektör parametreleri (normal / loş) |
| `config/target_path.yaml` | Hedef yolu: yol noktaları ve süreler |
| `up_week2/detection.py` | Tespit algoritması (ROS'suz, test edilebilir) |
| `up_week2/red_target_detector.py` | Tespit düğümü (ROS arayüzü) |
| `up_week2/target_path.py` | Yol dosyasını okuma, zaman → konum |
| `up_week2/target_mover.py` | Hedefi hareket ettiren düğüm |
| `up_week2/scene_geometry.py` | SDF okuma, kamera izdüşümü, görünürlük (değerlendirme için) |
| `up_week2/detection_evaluator.py` | Başarım ölçüm düğümü |
| `test/test_detection.py` | Birim testleri |
| `docs/` | Ekran görüntüleri ve ölçüm çıktıları |
| `RAPOR.md` | Kısa rapor |

## Düğümler

| Düğüm | Görev |
|---|---|
| `red_target_detector` | `/camera/image_raw`'ı işler, kırmızı hedefi bulur, sonuçları 4 topic'e yayınlar. Saniyede bir terminale kare sayısı, durum, merkez, alan ve ortalama işleme süresini yazar |
| `target_mover` | `target_path.yaml`'daki yolu sim zamanına göre hesaplar ve Gazebo'nun `set_pose` servisiyle hedefi taşır (30 Hz). Sim zamanını `/world/up_test_world/stats`'tan (~10 Hz) okur, aradaki süreyi gerçek saatle tamamlar; sim duraklatılınca hedef de durur. Komut verdiği konumu `/target_mover/pose`'a yazar |
| `detection_evaluator` | Hedefin bilinen konumunu kameraya izdüşürerek tespit oranı, yanlış tespit oranı ve merkez hatasını ölçer |
| `week2_bridge` (ros_gz_bridge) | `/world/up_test_world/stats` (Gazebo → ROS) ve `/world/up_test_world/set_pose` servisi |
| 1. hafta | `heartbeat_publisher`, `heartbeat_subscriber`, `camera_monitor`, kamera/IMU köprüsü (değişmeden çalışır) |

## Topic'ler

| Topic | Tip | Yayıncı | Açıklama |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` (rgb8, 640×480) | Gazebo → köprü | Kamera |
| `/vision/detections` | `vision_msgs/msg/Detection2DArray` | detector | Tüm adaylar, alana göre azalan. Her birinde `bbox.center.position.x/y` ve `bbox.size_x/y` (piksel). `results[0].hypothesis.score` = kontur alanı / kutu alanı. Aday yoksa boş dizi |
| `/vision/target_detected` | `std_msgs/msg/Bool` | detector | Kararlı tespit durumu (her karede, akış kesikken saniyede bir `false`) |
| `/vision/target_offset` | `geometry_msgs/msg/PointStamped` | detector | x, y ∈ [-1, 1]: hedef merkezinin görüntü merkezine göre konumu (x sağa, y aşağı +). z = hedef alanı / görüntü alanı. **Yalnızca tespit varken** yayınlanır |
| `/vision/debug_image` | `sensor_msgs/msg/Image` (bgr8) | detector | Kutu, merkez işareti, durum yazısı çizili görüntü (`publish_debug`) |
| `/target_mover/pose` | `geometry_msgs/msg/PoseStamped` | target_mover | Hedefe verilen konum (sim zamanı) |
| `/world/up_test_world/stats` | `ros_gz_interfaces/msg/WorldStatistics` | week2_bridge | Sim zamanı ve duraklatma durumu (~10 Hz, target_mover için). `/clock` 1000 Hz geldiği için kullanılmadı |
| `/world/up_test_world/set_pose` (servis) | `ros_gz_interfaces/srv/SetEntityPose` | week2_bridge | Hedefi taşıma |

Detektörün tüm çıktılarında `header.stamp` ve `header.frame_id` işlenen kameranın karesinden kopyalanır (`frame_id = static_camera_model/link/camera`).

### QoS

| Bağlantı | QoS | Neden |
|---|---|---|
| `/camera/image_raw` aboneliği | BEST_EFFORT, KEEP_LAST, derinlik 1 | Yalnızca en yeni kare işlenir; geciken kareler kuyrukta birikmez, gecikme büyümez. Köprünün RELIABLE yayıncısıyla uyumludur |
| `/vision/detections`, `/target_detected`, `/target_offset` | RELIABLE, KEEP_LAST 10 (varsayılan) | Küçük mesajlar, kaybolmamaları istenir |
| `/vision/debug_image` | RELIABLE, KEEP_LAST 1 | `rqt_image_view` (RELIABLE) ile uyumlu; eski kare tutulmaz |

## Parametreler (`red_target_detector`)

Hepsi `config/detector.yaml`'dan yüklenir ve `ros2 param set` ile çalışırken değiştirilebilir. Geçersiz değerler gerekçesiyle reddedilir.

| Parametre | Varsayılan (normal / loş) | Anlamı | Geçerli aralık |
|---|---|---|---|
| `hsv_lower` | `[170, 120, 50]` / `[170, 120, 25]` | HSV alt sınırı [H, S, V] | H 0-179, S/V 0-255 |
| `hsv_upper` | `[8, 255, 255]` | HSV üst sınırı. Alt H > üst H ise aralık 179 → 0 sarar (kırmızı için) | aynı, S/V alt ≤ üst |
| `min_area` | `150` | En küçük kabul edilen hedef alanı (piksel²) | ≥ 0 |
| `morph_kernel` | `5` | Açma/kapama çekirdek boyu (piksel), 1 = kapalı | 1-31 |
| `confirm_frames` | `2` | "Var" durumuna geçmek için art arda gereken aday karesi | ≥ 1 |
| `lost_frames` | `2` | "Yok" durumuna geçmek için art arda gereken boş kare | ≥ 1 |
| `stream_timeout` | `1.0` | Bu kadar saniye (gerçek zaman) kare gelmezse tespit yok | > 0 |
| `publish_debug` | `true` | Debug görüntüsü yayınlansın mı | |

Örnekler:

```bash
ros2 param set /red_target_detector min_area 20000          # hedef (~4000 px2) artık kabul edilmez
ros2 param set /red_target_detector min_area -5             # reddedilir: "min_area negatif olamaz"
ros2 param set /red_target_detector publish_debug false
# Kırmızı yerine mavi kutu (arka plan suyu H=105 olduğu için aralık dar tutulmalı):
ros2 param set /red_target_detector hsv_lower "[112, 150, 40]"
ros2 param set /red_target_detector hsv_upper "[125, 255, 255]"
```

## Tespit algoritması (`up_week2/detection.py`)

![Tespit adımları](docs/img/tespit_adimlari.png)

Üst satır: gerçek kamera karesi → HSV maskesi → açma + kapama → kontur ve kutu. Alt satır: aynı kareye yapay gürültü eklendiğinde maskedeki 295 bölge temizlemeden sonra 1'e iner.

1. **Encoding kontrolü:** Yalnızca `rgb8` ve `bgr8` kabul edilir. Boyutu tutmayan veya bozuk kare uyarıyla atlanır, düğüm çökmez. `cv_bridge` ile BGR'ye çevrilir (rgb8 ise kanallar yer değiştirir).
2. **BGR → HSV.** Renk tonu (H) ışık şiddetinden (V) ayrılır.
3. **Eşikleme:** `hsv_lower ≤ piksel ≤ hsv_upper`. Kırmızı H ölçeğinin iki ucunda olduğu için iki aralığın birleşimi alınır: [170, 179] ∪ [0, 8].
4. **Morfoloji:** Açma (tek tük gürültü pikselleri silinir), ardından kapama (hedef içindeki delikler kapanır), 5×5 elips çekirdek.
5. **Kontur:** `findContours` (yalnızca dış sınırlar), her kontur için alan ve sınırlayıcı kutu.
6. **Alan eşiği:** `min_area` altındaki adaylar atılır; kalanlar alana göre büyükten küçüğe sıralanır. En büyüğü hedeftir.
7. **Kararlılık (histerezis):** Durum "yok"ken art arda `confirm_frames` karede aday görülürse "var" olur, "var"ken art arda `lost_frames` boş karede "yok" olur. Tek karelik gürültü durumu değiştiremez. "Var" durumundayken aday görülmeyen karede son bilinen konum kullanılır.
8. **Akış takibi:** 10 Hz'lik zamanlayıcı son kareden beri geçen **gerçek** süreye bakar (sim duraklatılınca sim zamanı da durduğu için). `stream_timeout` aşılınca durum sıfırlanır ve `target_detected = false` yayınlanır. Kare geldiğinde kendiliğinden devam eder.

## Sahne (`worlds/test_world_w2.sdf`, dünya adı `up_test_world`)

1. haftanın nesneleri (zemin 8×8, kutu, silindir, küre, şamandıra + IMU, sabit kamera) korunmuştur. Konumlar metre, `x y z roll pitch yaw`.

| Nesne | Rol | Geometri / renk | Poz |
|---|---|---|---|
| `red_target` | Tek gerçek hedef, `set_pose` ile hareketli | küp 0.6 m, kırmızı | başlangıç `-2 3 1.4` |
| `occluder_wall` | Kamera ile hedef yolu arasındaki engel | 1.0 × 0.2 × 2.2, gri | `0 2 1.1` |
| `distractor_orange` | Kırmızıya yakın çeldirici (H ≈ 18-19) | küp 0.5 m, turuncu | `-0.7 0.8 0.25` |
| `obstacle_box` | Belirgin farklı çeldirici (H ≈ 118) | küp 1 m, mavi | `1 1 0.5` |
| `obstacle_cylinder` | Belirgin farklı çeldirici | silindir, yeşil | `-1.5 2 0.5` |
| `static_camera_model` | Sabit kamera, +y'ye bakar, FOV 60° | 640×480, 10 Hz | `0 -3 1.5 0 0 1.5708` |

**Aydınlatma:** Dosyadaki değerler normaldir. `lighting:=dim` verilince launch dosyası bu SDF'i okur; `scene/ambient` ile ışığın `diffuse` ve `specular` değerlerini 0.5 ile çarpıp geçici dizine (`/tmp/up_week2/test_world_w2_dim.sdf`) yazar. Ölçülen etki: hedefin ön yüz parlaklığı V = 97 → 48 (oran 0.49).

## Hedef yolu (`config/target_path.yaml`)

Her nokta için hedef bir önceki noktadan `move` saniyede doğrusal gider, sonra `hold` saniye bekler. Yol sim zamanına bağlıdır ve sürekli tekrar eder (tur süresi 47.25 s, hız ~0.4 m/s).

| # | Nokta | Konum (x, y, z) | Gidiş | Bekleme | Ne oluyor |
|---|---|---|---|---|---|
| 1 | `sabit_bekle` | (-2.0, 3.0, 1.4) | – | 6 s | Görüş alanında sabit (≥ 5 s) |
| 2 | `duvar_arkasi` | (0.0, 3.0, 1.4) | 5 s | 3 s | 2 m hareket, duvarın arkasına girer: önce kısmen, x ∈ [-0.25, 0.27] arasında tamamen kapanır |
| 3 | `kadraj_disi` | (4.5, 3.0, 1.4) | 11 s | 4 s | Duvardan çıkar, sağa gider ve kadrajdan çıkar (x > 3.95). ~7 s kadraj dışında kalır |
| 4 | `yeniden_gir` | (1.5, 2.5, 1.4) | 7.5 s | 2 s | Kameraya yaklaşarak yeniden girer |
| 5 | `baslangic` | (-2.0, 3.0, 1.4) | 8.75 s | – | Duvarın arkasından tekrar geçip başa döner |

## Doğrulama komutları

```bash
ros2 topic echo /vision/target_detected
ros2 topic echo /vision/target_offset
ros2 topic echo /vision/detections
ros2 topic hz /camera/image_raw
ros2 topic echo /up/heartbeat                # 1. hafta
# Kamera akışını kesme / yeniden başlatma: simülasyonu duraklat / devam ettir
ign service -s /world/up_test_world/control --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean --timeout 5000 --req 'pause: true'
ign service -s /world/up_test_world/control --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean --timeout 5000 --req 'pause: false'
colcon test --packages-select up_week2 && colcon test-result --verbose
```

## Ölçüm sonuçları (özet, ayrıntı `RAPOR.md` ve `docs/olcum/`)

| Aydınlatma | Kare (TAM / KISMİ / GÖRÜNMEZ) | Tespit oranı | Yanlış tespit | Ort. merkez hatası | Çeldiriciye düşen aday |
|---|---|---|---|---|---|
| Normal | 303 (157 / 70 / 76) | %99.4 | %1.3 | 0.39 px | 0 |
| Loş | 358 (179 / 83 / 96) | %99.4 | %0.0 | 0.36 px | 0 |

## Kaynaklar ve yapay zekâ desteği

- OpenCV belgeleri (`inRange`, `morphologyEx`, `findContours`, `boundingRect`), ros_gz_bridge belgeleri (servis köprüsü), vision_msgs mesaj tanımları, Gazebo Fortress SDF belgeleri.
- Paket yapısı, düğüm kodları, değerlendirme aracı, testler ve belgelerin hazırlanmasında yapay zekâ desteği (Claude) kullanıldı. Eşik değerleri simülasyondan alınan karelerdeki HSV ölçümlerine göre seçildi; tüm sonuçlar bu ortamda çalıştırılarak ölçüldü.

# up_week1: Under Pressure AUV Team, 1. Hafta

Gazebo Fortress'ta sualtı temalı bir test dünyası (`up_test_world`), Gazebo'dan ROS 2'ye kamera ve IMU köprüsü, kırmızı hedefi tespit eden `camera_monitor` düğümü ve `heartbeat_publisher` / `heartbeat_subscriber` düğüm çifti.

## Sürümler ve ortam

| Bileşen | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 22.04 LTS (Windows 11 üzerinde WSL2) |
| ROS 2 | Humble |
| Gazebo | Fortress (ignition-gazebo 6.18) |
| ros_gz_bridge | 0.244.x |
| Dil | Python 3.10 |

## Bağımlılıklar

Bütün bağımlılıklar `package.xml` içinde tanımlı: `rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `cv_bridge`, `python3-opencv`, `python3-numpy`, `launch`, `launch_ros`, `ament_index_python`, `ros_gz_bridge`, `ros_gz_sim`, `rqt_image_view`.

```bash
sudo apt install ros-humble-ros-gz ros-humble-cv-bridge ros-humble-rqt-image-view python3-opencv
# veya rosdep ile:
sudo apt install python3-rosdep && sudo rosdep init && rosdep update
rosdep install --from-paths src --ignore-src -y
```

## Derleme

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <depo-url> up_week1
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select up_week1
source install/setup.bash
```

## Çalıştırma

```bash
# Gazebo (arayüzlü) + köprü + camera_monitor + heartbeat düğümleri
ros2 launch up_week1 week1.launch.py

# Arayüzsüz (headless) çalıştırma
ros2 launch up_week1 week1.launch.py gui:=false

# Su görünümü efekti olmadan (derinlik kamerası köprülenmez)
ros2 launch up_week1 week1.launch.py underwater:=false

# Başka bir dünya dosyasıyla (ör. up_week2 bu launch'ı kendi dünyasıyla dahil eder)
ros2 launch up_week1 week1.launch.py world:=/tam/yol/dunya.sdf

# Kamera görüntüsü (ayrı terminalde)
ros2 run rqt_image_view rqt_image_view /camera/image_raw
# Hedef işaretli görüntü
ros2 run rqt_image_view rqt_image_view /camera/target_detection
# Su altı görünümlü görüntü
ros2 run rqt_image_view rqt_image_view /camera/underwater
```

## Düğümler

| Düğüm | Görev |
|---|---|
| `camera_monitor` | `/camera/image_raw`'a abone olur. Saniyede bir genişlik, yükseklik, encoding, toplam mesaj sayısı ve son 1 saniyede gelen mesaj sayısını raporlar. Akış kesildiğinde `VERI YOK` yazar ve sayaç artmaz. HSV maskesiyle en büyük kırmızı bölgenin merkezini bulur, işaretlenmiş görüntüyü `/camera/target_detection`'a yayınlar (yalnızca bir abone varsa). |
| `underwater_effect` | `/camera/image_raw` ve `/camera/depth`'e abone olur. Su altı görüntü oluşum modelini uygulayıp `/camera/underwater`'a yayınlar (bkz. Ekstra görevler). Parametreler: `attenuation_rgb`, `water_color_rgb`, `horizontal_fov`, `max_range`. |
| `heartbeat_publisher` | `/up/heartbeat`'e saniyede bir `"<ad> - <sıra no>"` mesajı yayınlar. |
| `heartbeat_subscriber` | `/up/heartbeat` mesajlarını terminale yazar. |
| `parameter_bridge` (ros_gz_bridge) | Kamera ve IMU verisini Gazebo'dan ROS 2'ye, okyanus akıntısı komutunu ROS 2'den Gazebo'ya aktarır (hepsi tek yönlü). |

## Topic'ler

| Topic | Tip | Kaynak, Hız |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` (rgb8, 640×480) | Gazebo kamera → köprü, sim zamanında 10 Hz |
| `/camera/target_detection` | `sensor_msgs/msg/Image` (bgr8) | `camera_monitor` |
| `/camera/depth` | `sensor_msgs/msg/Image` (32FC1, 320×240, m) | Gazebo derinlik kamerası → köprü, 1 Hz (`underwater:=true` iken) |
| `/camera/underwater` | `sensor_msgs/msg/Image` (rgb8, 640×480) | `underwater_effect`, her RGB karesinde |
| `/imu/data` | `sensor_msgs/msg/Imu` | Şamandıradaki IMU → köprü, 100 Hz |
| `/up/heartbeat` | `std_msgs/msg/String` | `heartbeat_publisher`, 1 Hz |
| `/ocean_current` | `geometry_msgs/msg/Vector3` | ROS → köprü → Gazebo Hydrodynamics (okyanus akıntısı) |

## Sahne (`worlds/test_world.sdf`, dünya adı `up_test_world`)

Konumlar metre, açılar radyan cinsinden; poz `x y z roll pitch yaw`.

| Nesne | Tip | Geometri / boyut | Poz |
|---|---|---|---|
| `ground_plane` | statik | düzlem 8 × 8 | `0 0 0 0 0 0` |
| `obstacle_box` | statik, mavi | kutu 1 × 1 × 1 | `1 1 0.5 0 0 0` |
| `obstacle_cylinder` | statik, yeşil | silindir r=0.5, h=1 | `-1.5 2 0.5 0 0 0` |
| `obstacle_sphere` | statik, sarı | küre r=0.5 | `2 -1.5 0.5 0 0 0` |
| `red_target` | statik, kırmızı hedef | kutu 0.6 × 0.6 × 0.6 | `0 3 0.5 0 0 0` |
| `floating_buoy` | dinamik, 5 kg, IMU'lu | küre r=0.25 | başlangıç `-1 -1 0.5 0 0 0`, yüzeyde z ≈ 4.17 |
| `static_camera_model` | statik kamera, FOV 1.047 rad | 640×480 RGB, 10 Hz + aynı pozda 320×240 derinlik kamerası, 1 Hz | `0 -3 1.5 0 0 1.5708` (+y'ye bakar) |

Kamera kadrajında `red_target`, `obstacle_box` ve `obstacle_cylinder` görünür.

## Ekstra görevler (PDF'te zorunlu olmayanlar)

| Ekstra | Uygulama | Doğrulama |
|---|---|---|
| Kaldırma kuvveti | `Buoyancy` sistemi, `graded_buoyancy`: z < 4 m su (1000 kg/m³), üstü hava (1 kg/m³) | Şamandıra z ≈ 4.17 m'de yüzüyor (beklenen batma derinliği ≈ 8 cm). IMU dururken a_z ≈ 9.80 m/s². |
| Su altı akışkan fiziği | Şamandırada `Hydrodynamics` sistemi (Fossen modeli). Küre için türetilmiş karesel sürükleme 0.5·ρ·C_d·A = 46.2 (C_d = 0.47), doğrusal sönüm ve okyanus akıntısı. | Tabandan yüzeye 1.02 s. Ölçülen en yüksek yükselme hızı 3.27 m/s (teorik limit hız ≈ 3.5 m/s). 0.3 m/s akıntıda sürüklenme hızı 0.300 m/s. |
| Gerçekçi su görünümü | Gazebo'da mavi-yeşil ortam ışığı ve arka plan. Fortress `<fog>`'u render etmediği için (kamera karesiyle doğrulandı) mesafeye bağlı su etkisi `underwater_effect` düğümünde, derinlik kamerasıyla fiziksel modelden üretiliyor. | `/camera/underwater`: kırmızı hedef 6 m'de neredeyse siyaha dönüyor, arka plan su rengine geçiyor. Efekt açıkken ham kamera hızı değişmiyor (aşağıya bakın). |

### Su görünümü modeli

Basitleştirilmiş su altı görüntü oluşum modeli (Jaffe-McGlamery / Akkaynak-Treibitz modellerinin tek katsayılı hâli), her piksel ve her renk kanalı için:

```
I_c = J_c · T_c + B_c · (1 − T_c),     T_c = exp(−β_c · d)
```

- `J`: Gazebo'nun ürettiği temiz renk.
- `d`: piksele giden ışın uzunluğu (derinlik × √(1 + x_n² + y_n²)).
- `β = (0.40, 0.10, 0.07) 1/m` (R, G, B): saf suyun soğurması (~650/550/450 nm'de yaklaşık 0.34 / 0.057 / 0.009 1/m) üzerine kıyı suyu saçılması eklendi.
- `B = (0.05, 0.30, 0.40)`: sonsuz uzaklıktaki suyun rengi.

Kırmızı en hızlı söndüğü için uzak nesneler mavi-yeşile kayar. 6 m'de kırmızı ışığın yalnızca %9'u kalır.

Kamera sabit ve hareket eden tek nesne şamandıra olduğu için derinlik 1 Hz'de alınıyor. Geçirgenlik haritası her derinlik karesinde bir kez hesaplanıyor. Derinlik kamerası 10 Hz'deyken WSL2'de ham kamera ~6 Hz'den ~1–2 Hz'e düşüyordu. 1 Hz'de 4–7 Hz'e geri döndü (ölçüldü). `camera_monitor` her zaman ham `/camera/image_raw` üzerinde çalışır, efektten etkilenmez.

**Ek kütle:** Katsayılar SDF'te tanımlı (0.5·ρ·V = 32.7 kg) ama `disable_added_mass` ile kapalı. Fortress ek kütleyi açık (explicit) yöntemle uyguluyor. 5 kg'lık şamandırada oran ≈ 6.5 olduğu için simülasyon sayısal olarak patlıyor (test edildi).

**Akıntıyı değiştirme** (m/s, dünya çerçevesi):

```bash
ros2 topic pub --once /ocean_current geometry_msgs/msg/Vector3 "{x: 0.3, y: 0.0, z: 0.0}"
```

## Doğrulama komutları

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /up/heartbeat
# Aktarım kesintisi testi: simülasyonu duraklat / devam ettir
ign service -s /world/up_test_world/control --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean --timeout 3000 --req 'pause: true'
ign service -s /world/up_test_world/control --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean --timeout 3000 --req 'pause: false'
colcon test --packages-select up_week1 && colcon test-result --verbose
```

**WSL2'de kamera hızı:** Kamera simülasyon zamanında 10 Hz'e ayarlı. Test makinesinde (Intel Iris Xe, WSLg D3D12) gerçek zaman oranı ≈ 1.0 iken alınan kare hızı saniyede 4–7 oldu. Darboğaz fizik değil render: WSL'nin D3D12 çeviri katmanında bir kareyi çizip geri okumak 100 ms'den uzun sürüyor, Gazebo da yetişemediği kareleri atlıyor. Yerel bir Ubuntu kurulumunda tam 10 Hz beklenir.

## Kaynaklar ve yapay zekâ desteği

- Gazebo Fortress örnek dünyaları (`graded_buoyancy.sdf`, `auv_controls.sdf`) ve ros_gz_bridge dokümantasyonu referans alındı.
- Kod incelemesi ve düzeltmeler (QoS, köprü yönü, `camera_monitor` raporu, paket bağımlılıkları, şamandıra fiziği) ile hidrodinamik modelin ve `underwater_effect` düğümünün kurulup ölçülmesi için yapay zekâ desteği (Claude) kullanıldı.

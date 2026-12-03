# Under Pressure AUV Team — 1. Hafta Raporu

**Aday:** Muhammed Said Eruslu
**Paket:** `up_week1` · **Ortam:** Ubuntu 22.04 · ROS 2 Humble · Gazebo Fortress (ignition-gazebo 6)
**Dünya:** `up_test_world` (`worlds/test_world.sdf`) · **Dil:** Python 3

---

## 1. Sistemin Veri Akışı

```
            Gazebo Fortress (up_test_world)
        ┌───────────────────────────────────────┐
        │  Sabit kamera sensörü (640x480, 10 Hz) │
        │  Derinlik kamerası (320x240, 1 Hz)     │
        │  IMU sensörü (şamandıra, 100 Hz)       │
        └───────────────────────────────────────┘
                        │ ignition.msgs
                        ▼
                 ros_gz_bridge (parameter_bridge)
                        │ sensor_msgs / std_msgs / geometry_msgs
      ┌─────────────────┼───────────────────────────┐
      ▼                 ▼                           ▼
/camera/image_raw   /imu/data                 /camera/depth
      │                                             │
      ▼                                             ▼
 camera_monitor  ──► /camera/target_detection   underwater_effect ──► /camera/underwater
 (abone + rapor)      (hedef işaretli görüntü)   (RGB + derinlik → su altı görünümü)

 heartbeat_publisher ──► /up/heartbeat (std_msgs/String, 1 Hz) ──► heartbeat_subscriber
```

Tüm bileşenler tek bir launch dosyasıyla (`launch/week1.launch.py`) başlatılır: Gazebo sunucusu/arayüzü,
köprü(ler), `camera_monitor`, `heartbeat_publisher`, `heartbeat_subscriber` ve (opsiyonel) `underwater_effect`.

### Topic'ler
| Topic | Tip | Kaynak |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` (rgb8, 640x480) | Gazebo kamera → köprü (yapılandırılmış 10 Hz) |
| `/camera/target_detection` | `sensor_msgs/Image` (bgr8) | `camera_monitor` (kırmızı hedef işaretli) |
| `/up/heartbeat` | `std_msgs/String` | `heartbeat_publisher` (ad + sıra no, 1 Hz) |
| `/imu/data` | `sensor_msgs/Imu` | Şamandıra IMU → köprü (opsiyonel) |
| `/camera/depth` | `sensor_msgs/Image` (32FC1, 320x240) | Derinlik kamerası → köprü (opsiyonel) |
| `/camera/underwater` | `sensor_msgs/Image` (rgb8) | `underwater_effect` (opsiyonel) |
| `/ocean_current` | `geometry_msgs/Vector3` | Hidrodinamik akıntı girişi (opsiyonel) |

---

## 2. Doğrulama Sonuçları

Tüm davranışlar canlı çalıştırılarak doğrulandı:

- **Tek launch:** `ros2 launch up_week1 week1.launch.py` ile Gazebo + tüm düğümler tek komutta başladı.
- **Sahne:** 8×8 m zemin, 3 sabit nesne (kutu / silindir / küre, ≥2 geometri), diğerlerinden ayrı kırmızı hedef
  ve araca bağlı olmayan sabit kamera doğrulandı. Her nesnenin görsel + çarpışma geometrisi tanımlı.
- **Kamera verisi:** `/camera/image_raw` üzerinde `640×480 rgb8` görüntü alındı; görüntüde kırmızı hedef + yeşil
  silindir + mavi kutu görünüyor (ekran görüntüsü eklendi).
- **camera_monitor:** Saniyede bir `genislik / yukseklik / encoding / toplam mesaj` raporu basıldı.
- **Kesinti testi:** Kamera aktarımı kesildiğinde `toplam` sayacı artmadı ve düğüm `VERI YOK (aktarim kesik)`
  bildirdi; aktarım geri geldiğinde veri almaya devam etti.
- **Heartbeat:** `heartbeat_publisher` → `/up/heartbeat` → `heartbeat_subscriber` zinciri çalıştı; mesajlar
  aday adı ve artan sıra numarası ile terminale yazıldı (`"Muhammed Said Eruslu - N"`).
- **Kalıcılık:** Simülasyon kapatılıp yeniden açıldığında sahne yerleşimi ve ROS arayüzleri korundu.
- **Testler:** `colcon test` → **3 test, 0 hata, 0 başarısızlık** (flake8 + pep257 geçti, copyright testi skip).

---

## 3. Karşılaşılan Sorunlar

1. **Arayüz render çökmesi (ogre2 / WSL2):** Gazebo arayüzü varsayılan `ogre2` motorunda WSL2'nin D3D12
   OpenGL katmanında `GL3PlusTextureGpu::copyTo` hatasıyla çöküyordu. Arayüz, sensörlerle aynı `ogre`
   motoruna alınarak kararlı hale getirildi.

2. **Arkada kalan Gazebo süreçleri:** Terminal penceresi X ile kapatıldığında `ign gazebo server/gui`
   süreçleri arkada yaşamaya devam ediyor, sonraki açılışta aynı dünya ikinci kez çalışıp `/camera/image_raw`
   topic'ine çakışık yayın yapıyordu; WSL2'nin yazılımsal render'ı boğulunca Gazebo ve rqt'de görüntü
   donuyordu. Launch dosyasına (a) açılışta sahipsiz Gazebo süreçlerini temizleme ve (b) pencere kapanışını
   Ctrl+C gibi düzgün sonlandırma (`nohup` + SIGHUP→SIGINT) eklenerek çözüldü.

3. **Düzensiz kare hızı / yanlış "kesik" alarmı:** WSL2 yazılımsal render'ında kamera hızı düzensiz
   (bir saniye birkaç kare, sonraki saniye hiç). `camera_monitor` başlangıçta tek boş pencereyi "kesik"
   sayıp yanlış alarm veriyordu. Art arda 3 saniye kare gelmeden önce kesinti ilan edilmeyecek şekilde
   düzeltildi; böylece gerçek kesinti hâlâ yakalanır, normal çalışmada yanlış alarm olmaz.

4. **Ek kütle sayısal kararsızlığı:** Hidrodinamik eklentisinde ek kütle / gövde kütlesi oranı ≈ 6.5 olunca
   Fortress'in açık (explicit) ek kütle yöntemi sayısal olarak patlıyordu (ODE hatası). Ek kütle katsayıları
   SDF'te tanımlı tutuldu ama `disable_added_mass` ile kapatıldı.

---

## 4. Tamamlanmayan / Sınırlamalar

- **Kamera hızı:** Sensör 10 Hz'e *yapılandırıldı* ancak WSL2 yazılımsal render'ında gerçekleşen hız
  ~2–6 Hz'dir. Donanımsal GPU hızlandırmalı bir Linux makinesinde yapılandırılan 10 Hz'e ulaşılması beklenir.
- **Su fiziği:** Gerçekçi su görünümü, su altı akışkan fiziği ve kaldırma kuvveti PDF'te *zorunlu değildir*;
  bu projede opsiyonel/ekstra olarak uygulanmıştır (bkz. aşağı).

### Opsiyonel (zorunlu olmayan) ekstra görevler — tamamlandı
- Kırmızı hedef tespiti ve işaretleme (`/camera/target_detection`).
- Derinlik tabanlı fiziksel su altı görünümü modeli (`/camera/underwater`).
- Şamandırada IMU sensörü (`/imu/data`) ve kademeli kaldırma kuvveti + hidrodinamik sönüm.
- Çalışma anında ayarlanabilir okyanus akıntısı girişi (`/ocean_current`).

---

## 5. Yapay Zekâ ve Kaynak Beyanı

- Proje; dünya tasarımı, düğüm kodları, launch dosyası ve bu rapor, **Anthropic Claude (Claude Code)**
  yapay zekâ asistanı desteğiyle geliştirilmiş; tüm tasarım kararları, hata ayıklama ve doğrulama adayın
  yönlendirmesiyle yürütülmüştür.
- Kullanılan açık kaynak bileşenler: ROS 2 Humble, Gazebo Fortress (ignition), `ros_gz_bridge`, `cv_bridge`,
  OpenCV, NumPy. Su altı görünümü modeli Jaffe–McGlamery / Akkaynak–Treibitz görüntü oluşum modellerinin
  basitleştirilmiş (tek katsayılı) hâline dayanır.

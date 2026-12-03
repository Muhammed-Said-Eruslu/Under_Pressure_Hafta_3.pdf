# up_week3: Under Pressure AUV Team, 3. Hafta (Son Gorev)

Araca bagli ileri bakan kamera, **EKF sensor fuzyonu**, onceden bilinmeyen bir
**labirentte otonom kesif** (hucre tabanli sag-el karari) ve **kirmizi
hedefe gorsel servolama** ile yaklasma. Calisma 1. (`up_week1`) ve 2. (`up_week2`)
hafta paketlerinin **uzerine** kuruludur ve onlarin dugumlerini yeniden kullanir.

| Labirent A (Gazebo) | Labirent B (Gazebo) | Kamera tespiti | RViz gercek / kestirilen iz |
|---|---|---|---|
| ![maze A](docs/img/maze_a_gazebo.png) | ![maze B](docs/img/maze_b_gazebo.png) | ![kamera](docs/img/kamera_tespit.png) | ![RViz](docs/img/rviz_gercek.png) |

---

## 1. Surumler ve ortam

| Bilesen | Surum |
|---|---|
| Isletim sistemi | Ubuntu 22.04 LTS (Windows 11 uzerinde WSL2) |
| ROS 2 | Humble |
| Gazebo | Fortress (ignition-gazebo 6) |
| Fizik motoru | DART (varsayilan) |
| ros_gz_bridge / ros_gz_sim | 0.244.x |
| OpenCV | 4.5.4 (python3-opencv) |
| Python | 3.10 |

> **WSL notu:** `gpu_lidar` derinlik render'i WSL2'nin d3d12 GL katmaninda bozuktur
> (tum isinlar minimum mesafe doner). Launch dosyasi bu yuzden `LIBGL_ALWAYS_SOFTWARE=1`
> ayarlayarak saf yazilimsal GL'ye (llvmpipe) zorlar; lidar o zaman dogru calisir.

## 2. Bagimliliklar

Hepsi `package.xml` icinde: `up_week1`, `up_week2`, `rclpy`, `std_msgs`,
`sensor_msgs`, `geometry_msgs`, `nav_msgs`, `vision_msgs`, `tf2_ros`,
`ros_gz_bridge`, `ros_gz_sim`, `ros_gz_interfaces`, `cv_bridge`, `python3-opencv`,
`python3-numpy`, `python3-yaml`, `python3-matplotlib`, `rviz2`, `rqt_image_view`.

```bash
sudo apt install ros-humble-ros-gz ros-humble-vision-msgs ros-humble-cv-bridge \
     ros-humble-rviz2 python3-opencv python3-yaml python3-matplotlib
# veya: rosdep install --from-paths src --ignore-src -y
```

## 3. Derleme (baska bir bilgisayarda)

Hafta 1 ve 2 paketlerinin kaynaklari `prerequisites/` altinda ayri ROS paketleri
olarak teslim edilir. Uc paket ayni calisma alaninin `src/` dizininde olmalidir.
`prerequisites/COLCON_IGNORE`, depodaki yedeklerin ikinci kez derlenmesini onler.
Calisma sirasinda dosyalar `get_package_share_directory` ile bulunur.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Muhammed-Said-Eruslu/Under_Pressure_Hafta_3.pdf.git up_week3
cp -a up_week3/prerequisites/up_week1 ./up_week1
cp -a up_week3/prerequisites/up_week2 ./up_week2
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select up_week1 up_week2 up_week3
source install/setup.bash
```

## 4. Calistirma

```bash
# Tek komutla her sey: Gazebo + arac + sensorler + onceki hafta dugumleri +
# state_estimator + maze_explorer. Gorev launch'tan sonra kendiliginden baslar.
ros2 launch up_week3 week3.launch.py

# Ikinci labirent, los aydinlatma
ros2 launch up_week3 week3.launch.py maze:=b lighting:=dim

# Farkli baslangic konumu/yonu (kod degismeden)
ros2 launch up_week3 week3.launch.py x:=0.90 y:=2.70 yaw:=1.5708

# Degerlendirme araci ile (ground truth'a gore olcum)
ros2 launch up_week3 week3.launch.py maze:=a evaluator:=true label:=a_normal

# RViz ile (kestirilen iz + kamera)
ros2 launch up_week3 week3.launch.py rviz:=true

# Hiz kaynagi kesintisi gosterimi (sim t=60s'de 5s DVL kesilir)
ros2 launch up_week3 week3.launch.py dropout_start:=60
```

Gazebo arayuzu `gui:=true` iken dunya dosyasindaki ustten kamera ayariyla acilir;
labirentin tamami kadraja girer. WSL canli arayuzu los isikta koyu render
edebilir. Video kosusunda `gui:=false rviz:=true` daha okunakli goruntu verir;
Gazebo sunucusu ve sensorler yine calisir. Genel Gazebo gorunumu `docs/img/`dedir.

| Launch argumani | Varsayilan | Anlami |
|---|---|---|
| `maze` | `a` | Labirent secimi: `a` veya `b` |
| `lighting` | `normal` | `normal` veya `dim` (isiklar ~0.45 siddet) |
| `x`, `y`, `yaw` | bos | Baslangic pozu (bos: `maze_<maze>.info`) |
| `gui` | `true` | Gazebo arayuzu (`false`: headless) |
| `rviz` | `false` | RViz goruntuleme (`config/week3.rviz`) |
| `evaluator` | `false` | `mission_evaluator` calissin mi |
| `label` | bos | Degerlendirme kosu etiketi |
| `dropout_start` | `-1.0` | DVL kesinti baslangici (sim s), `<0` kapali |

## 5. Dugumler

| Dugum | Paket | Gorev |
|---|---|---|
| `sensor_sim` | up_week3 | Gazebo kinematik hizindan **gurultulu + bias'li hiz** olcumu uretir (`/dvl/twist`); pozisyon alanini okumaz. Planli kesinti destekler. |
| `state_estimator` | up_week3 | **EKF** ile manyetometre + IMU gyro + DVL'yi birlestirir; `/odometry/filtered` (kovaryansli, TF) ve `/odometry/raw` yayinlar. |
| `maze_explorer` | up_week3 | Lidar + kestirimle **otonom kesif** (sag-el) ve kirmizi hedefe **gorsel servolama**. `/auv/cmd_vel`, `/explorer/path`, `/mission/complete`. |
| `mission_evaluator` | up_week3 | Ground truth + temas sensoruyle gorev/kestirim basarimi olcer; CSV/MD/grafik yazar. |
| `truth_path` | up_week3 | Yalniz `rviz:=true` iken gercek yolu RViz icin yayinlar; kontrol/fuzyona bagli degildir. |
| `red_target_detector` | up_week2 | `/camera/image_raw`'da kirmizi hedefi tespit eder; `/vision/*` yayinlar (onceki paketten). |
| `heartbeat_publisher/subscriber`, `camera_monitor` | up_week1 | Onceki haftanin canlilik ve kamera izleme dugumleri (korundu). |

## 6. Topic'ler

| Topic | Tip | Yon | Aciklama |
|---|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image | Gazebo→ROS | Araca bagli ileri kamera, 640×480, 10 Hz |
| `/imu/data` | sensor_msgs/Imu | Gazebo→ROS | IMU (aci hizi + ivme, gurultulu) |
| `/mag` | sensor_msgs/MagneticField | Gazebo→ROS | Manyetometre (mutlak yon referansi) |
| `/scan` | sensor_msgs/LaserScan | Gazebo→ROS | 2D lidar, 181 isin, ±90°, 8 m |
| `/dvl/twist` | geometry_msgs/TwistStamped | sensor_sim | Gazebo hizindan turetilmis gurultulu + bias'li govde hizi |
| `/auv/velocity_sensor_source` | nav_msgs/Odometry | Gazebo→ROS | Hiz olcumu girdisi; sensor_sim yalniz twist alanini okur |
| `/auv/ground_truth` | nav_msgs/Odometry | Gazebo→ROS | **Gercek** poz — yalnizca evaluator ve gorsellestirme |
| `/ground_truth/path` | nav_msgs/Path | truth_path | RViz acikken gercek yol gorsellestirmesi |
| `/auv/cmd_vel` | geometry_msgs/Twist | ROS→Gazebo | Surus komutu (linear.x m/s, angular.z rad/s) |
| `/auv/contacts` | ros_gz_interfaces/Contacts | Gazebo→ROS | Govde temasi (carpisma tespiti) |
| `/odometry/filtered` | nav_msgs/Odometry | state_estimator | **Fuzyon** kestirimi (kovaryansli), ≥20 Hz |
| `/odometry/raw` | nav_msgs/Odometry | state_estimator | Ham olu hesap (kiyas icin) |
| `/explorer/path` | nav_msgs/Path | maze_explorer | Kestirilen iz |
| `/mission/complete` | std_msgs/Bool | maze_explorer | Gorev tamamlandi (true, latch) |
| `/vision/target_detected` | std_msgs/Bool | red_target_detector | Kararli kirmizi tespiti |
| `/vision/target_offset` | geometry_msgs/PointStamped | red_target_detector | Hedef merkezinin normalize sapmasi (x,y∈[-1,1]) |
| `/vision/debug_image` | sensor_msgs/Image | red_target_detector | Tespit debug goruntusu |
| `/up/heartbeat` | std_msgs/String | heartbeat_publisher | Canlilik (1. hafta) |

## 7. TF agaci

```
odom ──(state_estimator EKF)──> base_link ──(sabit)──> sensor_link {kamera, imu, mag, lidar}
                                           ├──> left_wheel / right_wheel / caster
```

`odom → base_link` donusumu `state_estimator` tarafindan EKF kestiriminden
yayinlanir. `base_link` altindaki sensor/teker cerceveleri model SDF'inde sabittir.
`odom` cercevesi, bilinen baslangic pozunda baslatildigindan dunya ile cakisir.

## 8. Arac ve sensorler

**Arac (`models/auv/model.sdf`):** Deniz tabani uzerinde sabit yukseklikte seyreden
duzlemsel platform. Iki **kure** tahrik tekeri + bir destek ile **diferansiyel surus**
(DiffDrive eklentisi). Govde 0.5×0.35×0.14 m, kutle 6 kg. Hareket `/auv/cmd_vel`
(`geometry_msgs/Twist`, `linear.x`=ileri m/s, `angular.z`=sol+ rad/s).

> Fizik gerekcesi: WSL yazilimsal fiziginde kararli, guvenilir dogrudan hiz kontrolu
> tercih edildi. DART'ta silindir-zemin cizgi temasi traction uretmediginden tekerler
> **kure** modellendi (gz-sim diff_drive ornegindeki gibi). Gercekci itici/hidrodinamik
> fizik istege bagli gelistirme olarak degerlendirildi (bkz. RAPOR).

| Sensor | Topic | Olcum | Gurultu | Neden |
|---|---|---|---|---|
| Kamera | `/camera/image_raw` | 640×480 RGB, 10 Hz | piksel basina Gaussian std 0.005 | Kirmizi hedef tespiti (gorsel takip) |
| IMU | `/imu/data` | aci hizi + ivme | gyro std 0.009 rad/s, bias 0.0008 rad/s (z); ivme std 0.05 m/s² | Yaw hizi (surec + ham yon) |
| Manyetometre | `/mag` | manyetik alan | std 2e-7 T (~0.6°) | **Mutlak yon** (fuzyonda yon suruklenmesini sinirlar) |
| 2D Lidar | `/scan` | 181 isin, ±90°, 0.12–8 m | std 0.01 m | Duvar mesafeleri (kesif + guvenlik) |
| Simule hiz sensoru | `/dvl/twist` | Gazebo kinematik govde hizi vx, vy | std 0.02 m/s **+ sabit bias** (0.008, −0.004) m/s | Gurultulu hiz kaynagi; bias fuzyonun test edilmesini saglar |
| Temas | `/auv/contacts` | ikili fiziksel temas | temas olayina sayisal gurultu uygulanmaz | Carpisma tespiti (yalnizca evaluator) |

Gurultu/bias degerleri simulasyon olceginde makul buyuklukte secildi: DVL bias'i
(~0.008 m/s) 100 s'de ~0.8 m olu-hesap suruklenmesi yaratacak kadar belirgin, boylece
fuzyonun katkisi gozlemlenebilir; manyetometre gurultusu (~0.6°) yonun mutlak ama
gurultulu kalmasini saglar.

## 9. Filtre (EKF) tanimi

**Durum:** `s = [x, y, θ, v, ω]` (konum, yonelim, ileri hiz, yaw hizi).

**Surec modeli (unicycle, sabit hiz):**
```
x⁺ = x + v·cosθ·dt     θ⁺ = θ + ω·dt       v, ω sabit (+ surec gurultusu Q)
y⁺ = y + v·sinθ·dt
```

**Olcum modeli — hangi olcum hangi durumu duzeltir:**

| Olcum | Model (h) | Duzeltilen durum | R (varsayilan) |
|---|---|---|---|
| Manyetometre yaw = atan2(−m_y, m_x) | θ | yonelim θ (mutlak) | 0.03 rad² |
| IMU gyro z | ω | yaw hizi ω | 0.02 (rad/s)² |
| DVL ileri hiz | v | ileri hiz v | 0.08 (m/s)² |

Her olcum skaler EKF guncellemesiyle islenir (Jacobian H satiri yukaridaki duruma 1).
`q_std = [0.02, 0.02, 0.01, 0.30, 0.50]`.

**Ham odometri (`/odometry/raw`):** yalnizca gyro yaw hizini (mutlak duzeltme YOK →
surukлenir) ve bias'li DVL hizini olu-hesapla entegre eder. Fuzyon, manyetometreyle
yonu mutlak tuttugundan ham odometriye gore belirgin dusuk konum hatasi verir.

**Dayaniklilik:** bir olcum 2 s'den uzun gelmezse ilgili duzeltme atlanir, dugum
cokmeyip kalan sensorlerle kestirime devam eder ve durumu terminalde bildirir; olcum
geri gelince kendiliginden kullanilir (`dropout_start` ile gosterilebilir).

## 10. Kesif algoritmasi (`maze_explorer`)

Labirent duzeni **onceden bilinmez**; yalnizca `/scan` ve `/odometry/filtered` kullanilir.
Durum makinesi:

**EXPLORE — hucre tabanli sag-el:**
1. Her hucrede saga, one, sola ve geriye bu sirayla bak; yan lidar okumalarini
   aciklik karari icin kullan. Labirent disina cikan hucreleri secme.
2. WSL yazilim render'inda duz koridorun on lidar okumasinda sahte yakin duvar
   gorulebilir. Iki yan duvar varsa on yonu kisa gorunse bile ilerlemeyi dene.
3. Secilen komsu hucre merkezine kestirilen pozla ilerle. Komşu hucreye varilirsa
   yonu onayla; 4.5 s'de 0.4 m ilerlenemezse veya 12 s'de merkeze varilamazsa
   yonu gecici bloke edip yeniden karar ver.
4. Koridor ortalama kazanci varsayilan olarak 0'dır; calisma aninda ayarlanabilir. On mesafe
   `safety_margin` altina inerse yavasca geri cekil. Bu esik WSL lidar artefakti
   nedeniyle asiri buyutulemez; gercek carpismalar degerlendiricide ayrica sayilir.

**APPROACH — gorsel servolama:** kirmizi hedef `confirm_frames` kare kararli tespit
edilince, `/vision/detections` kutusunun piksel yuksekligi ile kestirilen menzil
1.8 m altinda ve alan payi `> 0.002` ise erken gecilir. Menzil olusmadiysa
yakindan gorunen (`|y| < 0.7`, alan `> 0.10`) hedef icin yedek gecis vardir.
Gorunur alan payi `< 0.0005` olursa kesfe donulur. Kismen ortulu hedef loşta
gorunurken bu esik takibi korur. Tutma, gorunur kutu yuksekligi `52–76 px`
arasindayken baslar; bu goruntu tabanli esik normal/los aydinlatmada alan
payindan daha kararli bir yakinlik kontroludur. Alan payi `> 0.08` iken de
tutma baslamaz. Arac dururken anlik piksel/menzil oynamasi tutmayi bozmaz;
merkez kaybi veya 0.10 m'den fazla yer degistirme tutmayi sifirlar.
`/vision/target_offset.x` hedefi yatayda merkeze alir (`ω = −vis_kp·x`).
Ardisik goruntulerde hedefin piksel yuksekligi `s=k/d` ve kestirilen hareket
farki kullanilarak `k` medyanla ogrenilir; hedefin dunya koordinati ve fiziksel
boyutu kontrolcuye verilmez. Gorsel menzil mevcut degilse on lidar menzilinden
kameranin 0.26 m ileri ofseti cikarilir. Celdiricilere yonelinmez (detektor
yalnizca kirmiziyi bildirir).

**DONE — gorev tamam:** `|x| ≤ offset_tol` ve kestirilen kamera mesafesi
`1.1 ± 0.25 m` kosulu `hold_time` (5 s) kesintisiz saglanirsa arac durur ve
`/mission/complete = true` yayinlar. Bagimsiz degerlendirici, gercek kamera
mesafesinin odevin `1.0 ± 0.25 m` bandinda oldugunu ayrica denetler.

## 11. Parametreler

Hepsi config dosyalarindan yuklenir; `maze_explorer` parametreleri `ros2 param set`
ile calisirken degistirilebilir (pozitif olmasi gereken parametrelerde ≤0 reddedilir).

**`config/controller.yaml` (maze_explorer):**

| Parametre | Varsayilan | Anlami |
|---|---|---|
| `odom_frame` | `odom` | Kestirim izinin referans cercevesi |
| `start_x`, `start_y`, `start_yaw` | 0.9 m, 0.9 m, 1.5708 rad | Baslangic pozu; launch tarafindan degistirilir |
| `cruise_speed` | 0.42 m/s | Seyir hizi |
| `turn_speed` | 0.9 rad/s | Azami donus hizi |
| `yaw_tol` | 0.12 rad | Ileri surusten once hizalanma esigi |
| `cell_tol` | 0.22 m | Komsu hucreye varis esigi |
| `cell_size` | 1.8 m | Bilinen izgara hucresi boyu |
| `open_thresh` | 1.3 m | Acik yon esigi |
| `drive_kp` | 1.6 | Hedef dogrultusu kazanci |
| `center_kp` | 0.0 | Koridor ortalama kazanci (deneysel) |
| `safety_margin` | 0.28 m | On mesafe guvenlik esigi |
| `approach_speed` | 0.22 m/s | Yaklasma hizi |
| `vis_kp_ang` | 1.2 | offset.x → yaw kazanci |
| `approach_kp` | 0.6 | mesafe hatasi → hiz |
| `target_distance` | 1.1 m | Kamera-hedef durma setpoint'i (odev bandi icinde) |
| `camera_forward_offset` | 0.26 m | Kameranin lidardan ileri mesafesi, yedek menzil icin |
| `distance_tol` | 0.25 m | Kestirilen mesafe toleransi |
| `offset_tol` | 0.1 | Merkez toleransi (normalize) |
| `hold_time` | 5.0 s | Kesintisiz saglama suresi |
| `confirm_frames` | 4 | Kararli tespit karesi |
| `min_target_area_entry` | 0.002 | Gorsel menzille yaklasmaya gecis icin alan payi |
| `min_target_area_keep` | 0.0005 | Yaklasmada hedefi izlemek icin alan payi |
| `min_target_height_hold` | 52 px | Uzak hedefte tutmayi baslatmama esigi |
| `max_target_height_hold` | 76 px | Fazla yakinken tutmayi baslatmama esigi |
| `max_target_area_hold` | 0.08 | Fazla yakinken tutmayi baslatmama esigi |
| `max_target_vertical_entry` | 0.95 | Erken geciste azami normalize dikey sapma |

**`config/estimator.yaml` (state_estimator):**

| Parametre | Varsayilan | Anlami |
|---|---|---|
| `rate` | 50 Hz | EKF yayin ve tahmin frekansi |
| `odom_frame`, `base_frame` | `odom`, `base_link` | TF cerceve adlari |
| `publish_tf` | true | odom→base_link yayinini ac |
| `q_std` | [0.02, 0.02, 0.01, 0.30, 0.50] | x, y, yaw, hiz ve yaw hizi surec gurultusu std |
| `r_yaw` | 0.03 rad² | Manyetometre yaw olcum kovaryansi |
| `r_omega` | 0.02 (rad/s)² | IMU gyro olcum kovaryansi |
| `r_v` | 0.08 (m/s)² | DVL ileri hiz olcum kovaryansi |
| `sensor_timeout` | 2.0 s | Eksik sensor uyari ve devre disi esigi |

**`config/sensors.yaml` (sensor_sim):**

| Parametre | Varsayilan | Anlami |
|---|---|---|
| `dvl_noise_std` | 0.02 m/s | DVL Gaussian gurultu std |
| `dvl_bias_x`, `dvl_bias_y` | 0.008, -0.004 m/s | DVL sabit hiz sapmasi |
| `publish_rate` | 20 Hz | Sentetik DVL yayin frekansi |
| `dropout_start` | -1 s | Kesinti baslangici; negatifse kapali |
| `dropout_dur` | 5 s | Kesinti suresi |
| `seed` | 12345 | Tekrarlanabilir DVL gurultusu icin rastgele tohum |

Tum dugumlerde `use_sim_time=true` yuklenir; sureler Gazebo simulasyon zamanidir.

```bash
# Ornek: guvenlik mesafesini buyut, gecersiz degeri reddet
ros2 param set /maze_explorer safety_margin 0.4
ros2 param set /maze_explorer cruise_speed -1   # reddedilir
```

## 12. Labirentler

`tools/make_maze.py` iki farkli duzeni uretir ve uzunluk, donus, cikmaz,
ayrim, dongu, gorus hatti ve sag-el erisebilirligini dogrular. Her biri 8x8 hucre,
1.8 m hucre araligi ve 14.4x14.4 m ic alan icerir. Koridor boslugu yaklasik
1.65 m, duvar yuksekligi 0.6 m'dir. Dis sinir tam kapalidir; baslangic bolgesi
(0,0) hucresidir. Planlarda her hucre 1.8 m'dir; alt sol kose (0,0).
Turuncu ve mavi celdiriciler yalnizca gorseldir; hucre kosesindedir ve
koridoru fiziksel olarak kapatan carpisma kutulari yoktur. Kirmizi hedefin
carpisma geometrisi vardir.

**maze_a** (S=baslangic, T=hedef, o=turuncu celdirici, x=mavi celdirici):
- Baslangic (0.90, 0.90), yon +y; hedef (8.10, 2.70).
- Turuncu celdirici (1.45, 5.05), mavi celdirici (5.05, 6.85).
- En kisa yol 16.2 m, 4 donus;
  7 cikmaz, 9 ayrim,
  2 ek dongu.
```
#################
#   #           #
# # # ### ##### #
# # # # #   #   #
# ### # ### # # #
#     # #       #
# ##### # #######
#       #       #
# ######### ### #
# #  x    # #   #
### ##### ### # #
#o  #   # #   # #
# ### # # # ### #
# # # # #T  #   #
# # # # ##### ###
#S#   #         #
#################
```

**maze_b** (S=baslangic, T=hedef, o=turuncu celdirici, x=mavi celdirici):
- Baslangic (0.90, 0.90), yon +y; hedef (8.10, 9.90).
- Turuncu celdirici (1.45, 5.05), mavi celdirici (5.05, 6.85).
- En kisa yol 16.2 m, 4 donus;
  9 cikmaz, 9 ayrim,
  2 ek dongu.
```
#################
#     #         #
# ### # # #######
# # #   #       #
# # ######### # #
#       #T  # # #
### # ### # # # #
#         # # # #
# ### ##### ### #
#   #x#   # #   #
##### # ### # ###
#o    # #   #   #
# ##### # ### # #
# #     #   # # #
# # ### ### ### #
#S#   #         #
#################
```

## 13. Degerlendirme araci

```bash
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal evaluator:=true label:=a_normal
```

Gorev bitince (veya 600 s sim zaman asiminda) `~/eval_results/` altina yazar:
`eval_<label>.md` (ozet), `.csv` (zaman serisi), `.png` (gercek/ham/fuzyon ustten
gorunus), `_err.png` (konum hatasi–zaman). Gercek konum yalnizca burada kullanilir;
engel carpismalari temas sensoruyle sayilir. Zemine normal govde temasi sayilmaz.

Olculenler: gorev basarisi, tamamlanma suresi, carpisma sayisi, kat edilen yol,
fuzyon/ham konum RMSE, kosu sonundaki konum hatasi (yolun %'si), gorev sonundaki
mesafe/merkez hatasi. Ayrintili sonuclar `RAPOR.md` ve `docs/olcum/`'da.

## 14. Sinirliliklar

- **Kamera FPS:** WSL yazilimsal render'da kamera cogunlukla 4–9 Hz (ayar 10 Hz);
  detektor bu olculen hizlarda calisir.
- **gpu_lidar:** yalnizca `LIBGL_ALWAYS_SOFTWARE=1` ile dogru (launch otomatik ayarlar).
- DVL bias'i fuzyonda tahmin edilmedigi icin uzun kosularda fuzyon konumunda yon-yonlu
  (along-track) kucuk bir artik sapma kalir; yine de ham odometriden dusuktur.
- `/dvl/twist` fiziksel bir DVL degil, Gazebo kinematik hizindan turetilen
  sentetik olcumdur. Ham kinematik hiz yalnizca sensor_sim icinde gurultu ve bias
  eklemek icin kullanilir; konum alani kullanilmaz.

## 15. Kaynaklar ve yapay zeka destegi

- ROS 2 Humble, Gazebo Fortress (DiffDrive / OdometryPublisher / Imu / Magnetometer /
  Contact / gpu_lidar sistem eklentileri), ros_gz_bridge, OpenCV, vision_msgs belgeleri.
- SDFormat sensor semasi: https://sdformat.org/spec/1.7/sensor/ (kamera piksel gurultusu).
- gz-sim `diff_drive.sdf` ornegi (kure teker yaklasimi).
- EKF ve unicycle modeli standart literatur; kod, dunya ureticisi, degerlendirme araci
  ve belgeler **yapay zeka destegi (Claude ve Codex)** ile hazirlandi. Tum degerler bu ortamda
  calistirilarak olculdu; tasarim kararlari RAPOR.md'de gerekcelendirildi.

## 16. Teslim kanitlari

Son sekiz kosu **8/8 basari, 0 fiziksel temas** ve 8/8 fuzyon RMSE kazanimi verdi.
Son konum orani 7/8 kosuda <%3; B/los/kuzey kosusunda %3,02'dir.
Tam tablo ve aciklamalar [`RAPOR.pdf`](RAPOR.pdf) ile [`RAPOR.md`](RAPOR.md),
ham olcumler [`docs/olcum/`](docs/olcum/), PDF ister denetimi
[`docs/UYGUNLUK_DENETIMI.md`](docs/UYGUNLUK_DENETIMI.md) icindedir.
Bes saniyelik DVL kesintisi ve canli parametre degisikligi ayri kanitlandi.
Adayin kendi sesiyle 6–10 dakikalik kesintisiz demo videosu henuz cekilmemistir;
[`docs/VIDEO_KONUSMA_METNI.md`](docs/VIDEO_KONUSMA_METNI.md) sade cekim akisidir.

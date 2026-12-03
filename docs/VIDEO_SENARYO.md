# Demo videosu çekim akışı (6–10 dakika)

Bu dosya, kullanıcının **kendi sesiyle** kaydedeceği sunum için konuşma ve ekran akışıdır.
Koşu videosu kaydedilmiş veya seslendirilmiş değildir.

| Zaman | Ekran | Anlatılacak nokta |
|---|---|---|
| 0:00–0:45 | README ve paket ağacı | Projenin amacı, ROS 2 Humble/Gazebo ortamı, önceki haftaların kamera ve dedektör bileşenleri |
| 0:45–1:45 | `docs/img/maze_a_gazebo.png`, `maze_b_gazebo.png`; README planları | İki gerçek Gazebo labirenti, hedef/çeldirici ve otomatik geometri kontrolleri |
| 1:45–3:00 | `RAPOR.md` veri akışı ve `state_estimator.py` | IMU gyro, manyetometre, DVL ve EKF; ham/füzyon/gerçek karşılaştırması |
| 3:00–4:15 | `maze_explorer.py`, `docs/img/rviz_gercek.png` | Sağ el kuralı, lidar ön okuma artefaktı, ilerleme ile duvar doğrulama |
| 4:15–5:15 | `kamera_tespit.png`, `celdirici_kamera.png` | Kırmızı tespit, turuncu çeldiricide `target_detected=false`, yaklaşma ve 5 saniye tutma |
| 5:15–7:00 | Önceden **kesintisiz kaydedilmiş** tek bir otonom koşu; yalnızca oynatma hızlandırılabilir | Launch'tan `/mission/complete`'e tüm hareket, ara kesme olmadan |
| 7:00–8:45 | `RAPOR.md`, `docs/olcum/dvl_kesinti.png`, `param_etki.txt` | 8/8 başarı, 0 temas, füzyon üstünlüğü, canlı parametre etkisi, 5 s kesinti; bir koşudaki %3,02 konum hatası |

Canlı koşu kaydı için terminalin ve Gazebo/RViz penceresinin okunur olduğundan emin olun.
Tek kesintisiz deneme için `bash tools/run_mission.sh b dim video_demo 800` komutu
başlangıçtan `GOREV TAMAM` ve değerlendirici sonucuna kadar ekranda kalabilir.
Kendi sesinizle şu kararları ayrıca gerekçelendirin: küre tekerli doğrudan hız kontrolü
(silindir teker ve itici alternatifi); kamera, IMU, manyetometre, lidar ve bias'lı DVL
gürültüleri (eklenmeyen derinlik sensörü/akıntı modeli); EKF durum ve ölçüm modelleri;
sağ el keşfinin lidar artefaktı ve sapmaya karşı zayıflığı; görsel yaklaşma kazançları;
bir koşudaki %3,02 son konum hatası, kamera FPS ve kesintili sürüş sınırlamaları.
Tek koşu kaydı kesilip başka koşuyla birleştirilmemelidir. Videoda adayın kendi
sesi duyulmalı; hazır ekran görüntüleri kendi sesli anlatımın yerini tutmaz.

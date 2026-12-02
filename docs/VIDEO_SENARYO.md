# Demo videosu çekim akışı (6–10 dakika)

Bu dosya, kullanıcının **kendi sesiyle** kaydedeceği sunum için konuşma ve ekran akışıdır.
Koşu videosu kaydedilmiş veya seslendirilmiş değildir.

| Zaman | Ekran | Anlatılacak nokta |
|---|---|---|
| 0:00–0:45 | README ve paket ağacı | Projenin amacı, ROS 2 Humble/Gazebo ortamı, önceki haftaların kamera ve dedektör bileşenleri |
| 0:45–1:45 | `docs/img/maze_a_genel.png`, `maze_b_genel.png` | İki labirentin kapalı sınırları, hedef/çeldirici, otomatik geometri kontrolleri |
| 1:45–3:00 | `RAPOR.md` veri akışı ve `state_estimator.py` | IMU gyro, manyetometre, DVL ve EKF; ham/füzyon/gerçek karşılaştırması |
| 3:00–4:15 | `maze_explorer.py`, `docs/img/rviz_iz.png` | Sağ el kuralı, lidar ön okuma artefaktı, ilerleme ile duvar doğrulama |
| 4:15–5:15 | `docs/img/kamera_tespit.png`, dedektör kodu | Kırmızı hedef tespiti, normalize offset, yaklaşma ve 5 saniye tutma |
| 5:15–7:00 | Terminalde `ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal gui:=true rviz:=true` | Canlı simülasyonda sensör topic'leri, hareket, hedefe yaklaşma ve `/mission/complete` |
| 7:00–8:15 | `RAPOR.md` Tablo 1 ve `docs/olcum/` | 8 koşu, %87,5 başarı, füzyon üstünlüğü, DVL kesintisi ve dürüst sınırlamalar |

Canlı koşu kaydı için terminalin ve Gazebo/RViz penceresinin okunur olduğundan emin olun.
Canlı koşu bitmezse önceden üretilmiş CSV/grafik ve logları gösterin; bunları canlı sonuç
olarak sunmayın. RViz görüntüsü başarıyla alınırsa `docs/img/` içine ayrıca kaydedin.

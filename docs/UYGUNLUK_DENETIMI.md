# Hafta 3 PDF isterleri - son uygunluk denetimi

Kaynak: `Under_Pressure_Hafta_3.pdf`, 4 sayfa. Bu tablo belge isterlerini kod, gerçek koşu ve dosya kanıtıyla karşılaştırır. PDF içindeki teknik isterler, kullanıcının “eksik istemiyorum” talebi uyarınca kontrol ölçütü olarak alınmıştır.

| İster | Son kanıt | Durum |
|---|---|---|
| Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, Python; önceki haftalar üzerine kurulum | README sürümleri, `prerequisites/up_week1`, `prerequisites/up_week2`, tek launch | Doğrulandı |
| Önceki haftaların heartbeat, kamera izleme ve kırmızı dedektörü ayrı paketlerden çalışır | `launch/week3.launch.py`; koşu loglarında heartbeat, `camera_monitor`, dedektör | Doğrulandı |
| Araç modeli, fizik, 640×480 ve 10 Hz kamera | `models/auv/model.sdf`, SDF `ign sdf -k` geçerli | Yapılandırma doğrulandı; WSL yazılım render'ında fiili FPS çoğunlukla 4–9 |
| IMU, hız kaynağı, lidar, kamera, ek manyetometre; gürültü ve DVL bias'ı | SDF sensör `<noise>` alanları, `config/sensors.yaml`, README tablosu | Doğrulandı |
| Aday EKF'si; filtrelenmiş/ham odometri, kovaryans, odom→base_link TF, ≥20 Hz | `state_estimator.py`, `config/estimator.yaml`; canlı `/odometry/filtered` yaklaşık 47–48 Hz | Doğrulandı |
| >2 s sensör kesilince uyarı, kalan sensörlerle sürme, geri dönüşte kullanım | `dvl_kesinti_log.txt`; 35–40 s kesinti, 2 s uyarısı ve yeniden kullanım | Doğrulandı |
| Ground truth yalnız değerlendirme ve görselleştirmede | `mission_evaluator`, `truth_path`, `dropout_audit`; `sensor_sim` ayrı hız kaynağının yalnız `twist` alanını okur | Kaynak kod denetlendi; DVL sentetik sensördür |
| İki farklı ≥12×12 m kapalı labirent, koridor/duvar/uzunluk/dönüş/çıkmaz/ayrım/döngü | `make_maze.py` otomatik kontrol; `worlds/maze_a.sdf`, `maze_b.sdf` SDF doğrulaması; README planları dünyalarla eşleşiyor | Doğrulandı; dışarıdan açık kapı yerine tek iç başlangıç bölgesi var |
| Hedef başlangıçtan görünmez; iki çeldirici, yakın-kırmızı olan keşifte görülür ve izlenmez | Üretici görüş hattı kontrolü; `docs/img/celdirici_kamera.png` ve `.txt`: 6145 turuncu piksel, `target_detected=false` | Doğrulandı |
| Aynı kod her iki labirentte ve ışıkta; başlangıç x/y/yaw launch argümanları | Sekiz koşu, `run_delivery_matrix.sh`; `launch/week3.launch.py` | Doğrulandı |
| Düzen/hedef koordinatı kontrolcü veya füzyona gömülü değil | `maze_explorer.py`, `state_estimator.py`; hedef koordinatı yalnız değerlendirme parametresine verilir | Kaynak kodla doğrulandı |
| Özerk keşif, 10 sim dakikasında görev, görsel takip, 5 s tutma, durma ve `/mission/complete` | Sekiz değerlendirici özeti ve koşu logları; süre 53,7–67,7 s | Doğrulandı |
| Kontrol parametreleri YAML'dan ve canlı değişir, geçersiz değer reddedilir | `config/controller.yaml`, `docs/olcum/param_etki.txt`: hız komutu 0,42→0,20; `safety_margin=0` ret | Doğrulandı |
| En az 8 koşu: iki labirent × normal/loş × iki başlangıç yönü | `docs/olcum/eval_*_delivery.{md,csv,png}` ve `_err.png`, `RAPOR.md` | Doğrulandı |
| Başarı ≥%80; çarpışma 0; füzyon RMSE < ham | Son matris 8/8 başarı, toplam 0 temas, 8/8 RMSE kazanımı | Doğrulandı |
| Son konum hatası kat edilen yolun <%3'ü | 7/8 koşu; B/loş/kuzey 0,446/14,76 = **%3,02** | **Hedef bir koşuda sağlanmadı**; raporda açıklanıyor |
| Gerçek/ham/füzyon yol ve hata-zaman grafikleri | Her son koşuda `eval_*_delivery.png` ve `_err.png` | Doğrulandı |
| 5 s hız kaynağı kesintisinde konum hatası değişimi | `dvl_kesinti.{md,csv,png}`: EKF 0,191→0,248→0,190 m | Doğrulandı; ayrı kesintili keşif stresinde duvar teması riski görüldü |
| Dört gerçek ekran görüntüsü | `maze_a_gazebo.png`, `maze_b_gazebo.png`, `kamera_tespit.png`, `rviz_gercek.png` | Doğrulandı; plan/çizim yerine gerçek Gazebo ve RViz yakalaması |
| Kaynak, bağımlılıklar, README, rapor ve AI açıklaması | Bu depo, `prerequisites/`, `README.md`, üç sayfalık `RAPOR.pdf`, kaynaklar | Doğrulandı; PDF sayfaları görsel denetlendi |
| GitHub erişimi ve teslim commit/etiketi | `https://github.com/Muhammed-Said-Eruslu/Under_Pressure_Hafta_3.pdf`; ilk teslim `teslim-hafta3-final`, GUI/metin düzeltmesi `teslim-hafta3-gui-fix` | Açık depo; iki sürüm ayrı etiketlerde |
| Adayın kendi sesiyle 6–10 dk demo, kesintisiz tam koşu | `docs/VIDEO_SENARYO.md` yalnız çekim akışıdır | **Eksik; adayın kaydetmesi gerekir** |
| İlandan itibaren 7 gün ve bireysel çalışma; görüşmede kodu açıklama/değiştirme | İlan tarihi ve görüşme henüz sağlanmadı | Dış bağlam gerektirir, doğrulanamaz |

**Denetim sonucu:** Yazılımın standart sekizli matrisi başarı ve sıfır temas hedeflerini sağlıyor. “Tam uyum / 0 eksik” denemez: kişisel anlatımlı video yok, WSL'de fiili kamera hızı 10 Hz'i sürekli tutmuyor, bir koşuda konum oranı %3,02 ve dış sınırda açık fiziksel giriş yok. Kesintili stres sürüşünde görülen temaslar ayrıca raporlanmıştır.

**4 Aralık GUI ek kontrolü:** Gazebo labirentleri artık üstten kadrajla açılıyor.
B/loş ek koşusu da başarılı ve 0 temaslıydı; son konum hatası %3,1 olduğundan
%3 hedefi hâlâ koşulsuz sağlanmıyor. WSL'nin canlı Gazebo görüntüsü loşta koyu
kalabildiği için video akışı RViz'i kullanır; Gazebo sunucusu arka planda çalışır.

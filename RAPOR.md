# Under Pressure - Hafta 3 Raporu

**Paket ve ortam:** `up_week3`; Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress/DART. Önceki haftaların `up_week1` ve `up_week2` paketleri ayrı paketler olarak yeniden kullanılır; kaynak kopyaları `prerequisites/` içindedir.

## 1. Sistem ve tasarım kararları

Tek `week3.launch.py` dünyayı, aracı, ROS-Gazebo köprülerini, önceki haftaların heartbeat/kamera/dedektör düğümlerini, `sensor_sim`, kendi yazdığım `state_estimator` ve `maze_explorer` düğümlerini başlatır. Veri akışı: kamera -> kırmızı dedektörü -> görsel sapma/kutu; IMU + manyetometre + gürültülü DVL -> EKF -> filtrelenmiş odometri; lidar + filtrelenmiş odometri + görsel tespit -> keşif ve `/auv/cmd_vel`. Gerçek konum yalnız değerlendirme ve RViz izi için kullanılır. `sensor_sim`, ayrı Gazebo hız kaynağının yalnız **twist** alanına gürültü ve bias ekler; kaynağın konum alanını okumaz.

Araç düzlemsel diferansiyel sürüşlüdür; DART'ta silindir tekerlerin çekiş sorunu nedeniyle küre teker seçildi. İtici/hidrodinamik model daha gerçekçi olabilirdi; bu ödevde tekrarlanabilir hız kontrolü seçildi. Gövde 0,50 × 0,35 m, duvarlar 0,60 m, koridor boşluğu yaklaşık 1,65 m'dir. 640 × 480 / 10 Hz ileri kamera, IMU, manyetometre, lidar ve DVL benzeri hız ölçümü vardır. Gürültü ve bias değerleri README'deki sensör tablosunda verilmiştir.

EKF durum vektörü `[x,y,yaw,v,omega]` ve tek-izli hareket modeli kullanır. Manyetometre mutlak yaw'ı, IMU jiroskopu açısal hızı, DVL ileri hızı düzeltir; ham odometri karşılaştırma için ayrıca yayınlanır. 50 Hz ayarıyla `/odometry/filtered` ve kovaryans/TF yayınlanır (canlı gözlemde yaklaşık 47-48 Hz). Bir sensör 2 saniyeyi aşınca filtre kalan ölçümlerle sürer ve geri dönüşü bildirir. Nav2, slam_toolbox, Cartographer veya robot_localization kullanılmadı.

## 2. Labirent ve kontrol

`make_maze.py`, iki farklı 14,4 × 14,4 m kapalı labirent üretir; kısa yol 16,2 m ve dört dönüş, sırasıyla 7/9 çıkmaz, 9 ayrım ve ikişer ek döngü doğrulanır. Hedef başlangıçtan görünmez. Her labirentte mavi ve kırmızıya yakın turuncu çeldirici bulunur. Turuncu çeldirici sağ-el keşfinin erken ziyaret ettiği hücreye kondu; gerçek kamera karesinde görünürken `/vision/target_detected=false` kaydedildi. Başlangıç içerideki tek başlangıç hücresidir.

Keşif, düzen veya hedef koordinatı olmadan hücre tabanlı sağ-el kuralını uygular. WSL/llvmpipe `gpu_lidar` düz koridorda önde sahte yakın duvar üretebildiği için yan okumalarla yön seçilir; öne gidiş gerçek ilerlemeyle doğrulanır. Engel veya süre aşımında yön geçici bloke edilir. Kırmızı tespit kararlı olunca normalize yatay görüntü sapmasıyla hedef merkezlenir; görünen kutu boyu ve robotun kendi hareketiyle görsel menzil kestirilir. 52-76 px görünür yükseklik yakınlık kontrolüdür; hedef görünür ve merkezdeyken araç durarak 5 saniye bekler. Bağımsız değerlendirici son gerçek kamera-hedef yüzey mesafesini `1,0 ± 0,25 m` ve merkez hatasını `≤0,1` olarak denetler. Hedefin bilinen dünya koordinatı kontrolcüde bulunmaz.

## 3. Sekiz koşuluk değerlendirme

Her labirentte normal/loş ışıkta ikişer koşu yapıldı; `yaw0` aynı konumda farklı ilk yönelimdir. Aşağıdaki sayılar **son kaynak sürümünün** `docs/olcum/eval_*_delivery` dosyalarından alınmıştır. Süreler simülasyon zamanıdır; başarı kararı bağımsız değerlendiricinindir.

| Koşu | Başarı | Süre s | Temas | Yol m | RMSE füzyon/ham m | Son konum m/% yol | Son yaw ° | Hedef mesafe m / merkez |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| A normal kuzey | EVET | 53,7 | 0 | 14,22 | 0,244 / 0,379 | 0,359 / %2,52 | 0,74 | 0,123 / 0,000 |
| A normal yaw0 | EVET | 55,0 | 0 | 14,39 | 0,232 / 0,584 | 0,354 / %2,46 | 0,72 | 0,175 / 0,005 |
| A loş kuzey | EVET | 54,1 | 0 | 14,36 | 0,247 / 0,629 | 0,366 / %2,55 | 0,40 | 0,089 / 0,002 |
| A loş yaw0 | EVET | 54,4 | 0 | 14,52 | 0,240 / 0,695 | 0,369 / %2,54 | 0,25 | 0,091 / 0,039 |
| B normal kuzey | EVET | 67,7 | 0 | 15,91 | 0,325 / 0,750 | 0,435 / %2,73 | 1,53 | 0,047 / 0,016 |
| B normal yaw0 | EVET | 56,3 | 0 | 14,85 | 0,259 / 0,660 | 0,406 / %2,73 | 1,03 | 0,176 / 0,002 |
| B loş kuzey | EVET | 55,9 | 0 | 14,76 | 0,288 / 0,550 | 0,446 / **%3,02** | 1,09 | 0,166 / 0,003 |
| B loş yaw0 | EVET | 57,8 | 0 | 14,96 | 0,267 / 0,601 | 0,420 / %2,81 | 1,13 | 0,185 / 0,016 |

**Toplam:** 8/8 görev başarısı (%100), 0 temas, 8/8 koşuda füzyon RMSE < ham; ortalama RMSE 0,263 / 0,606 m. Tüm süreler 600 s altında. Son konum hatası **7/8 koşuda <%3**; B/loş/kuzey oranı yuvarlanmamış hesapla yaklaşık %3,02'dir. DVL bias'ı durum vektöründe tahmin edilmediğinden küçük artık sürüklenme kalır. Gerçek, füzyon ve ham iz ile zaman-hata grafikleri her koşunun PNG/CSV dosyasındadır.

## 4. Ek doğrulamalar ve sınırlar

Beş saniyelik ayrı DVL kesintisinde (sim t=35-40 s) EKF ortalama konum hatası önce/sırasında/sonrasında **0,191 / 0,248 / 0,190 m**; ham hata **0,330 / 0,580 / 0,811 m** ölçüldü (`docs/olcum/dvl_kesinti.*`). Estimator 2 s sonra kesintiyi bildirdi, veri gelince yeniden kullandı. Canlı `ros2 param set` ile `cruise_speed` 0,42 -> 0,20 m/s değiştirildi ve komut logunda aynı etki görüldü; `safety_margin=0,0` reddedildi (`docs/olcum/param_etki.txt`).

Tamamlanmamış veya koşullu noktalar: WSL yazılımsal render'da kamera 10 Hz yapılandırılmış olsa da fiili hız çoğunlukla 4-9 kare/s'dir. DVL kesintili keşif stres denemesinde, veri geri geldikten sonra duvar temasları gözlendi; sekiz standart koşuya dahil edilmedi, kontrol dayanıklılığı sınırıdır. Dış çeperde açık kapı yoktur; araç tek iç başlangıç bölgesinde doğar. Adayın **kendi sesiyle 6-10 dakikalık, kesintisiz tam koşu içeren demo videosu henüz çekilmedi**; çekim akışı `docs/VIDEO_SENARYO.md` içindedir. Kod, test, dünya/araç modeli ve belgelerde Claude Opus 4.8 ile Codex yapay zekâ desteği kullanıldı; yöntem ve sonuçlar burada açıklanmıştır.

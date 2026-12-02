# Under Pressure — Hafta 3 Raporu: Otonom Labirent Keşfi ve Görsel Hedefe Ulaşma

**Paket:** `up_week3` · **Ortam:** ROS 2 Humble + Gazebo Fortress (ign-gazebo 6, DART),
WSL Ubuntu-22.04 · **Önceki paketler:** `up_week1` (Gazebo + kamera/IMU altyapısı),
`up_week2` (kırmızı hedef dedektörü) yeniden kullanıldı.

---

## 1. Sistem Mimarisi ve Veri Akışı

Tek komut tüm sistemi başlatır:
`ros2 launch up_week3 week3.launch.py maze:=a|b lighting:=normal|dim [x:= y:= yaw:=]`

```
Gazebo (maze_<a|b>.sdf)
  ├─ kamera /camera/image_raw ─┐
  ├─ IMU /imu/data             │
  ├─ manyetometre /mag         ├─► state_estimator (EKF) ─► /odometry/filtered (+TF, +kovaryans)
  ├─ lidar /scan               │                         └─► /odometry/raw (ham, karşılaştırma)
  ├─ /auv/ground_truth ─► sensor_sim ─► /dvl/twist (gürültü+bias)
  └─ temas /auv/contacts
/camera/image_raw ─► red_target_detector (up_week2) ─► /vision/target_detected (Bool)
                                                      └─► /vision/target_offset (PointStamped)
/scan + /odometry/filtered + /vision/* ─► maze_explorer ─► /auv/cmd_vel, /explorer/path, /mission/complete
tüm veriler (yalnız değerlendirmede ground_truth) ─► mission_evaluator ─► metrik + grafik + CSV/MD
```

Araç fiziği **güvenilir hız kontrolü** olarak seçildi: `cmd_vel` → diferansiyel sürüş +
sabit yüzdürme/sürükleme; gerçekçi itici modeli kapsam dışı bırakıldı (ödev izni).

---

## 2. Durum Kestirimi (EKF) — tasarım ve gerekçe

**Durum:** `[x, y, θ, v, ω]`, tek-tekerlek (unicycle) süreç modeli. **Ölçümler:**
manyetometreden **mutlak** yaw (`atan2(-my, mx)`, dünya alanı +x), IMU jiroskopundan ω,
DVL'den v. Başlangıç bilinen poz (launch parametresi, ground-truth değil).

**Neden manyetometre?** Gazebo IMU oryantasyonu jiroskop entegralidir — **sürüklenir** ve
spawn'a görelidir (ölçüldü: IMU yaw 100.7° iken gerçek 176.2°). Manyetometre mutlak yön
verir; EKF füzyonu bunu kullanınca pozisyon kestirimi hamına göre belirgin düzelir.

**Sonuç:** Sekiz koşunun tamamında füzyon RMSE ham odometriden düşüktür (Tablo 1).
EKF /odometry/filtered'ı ≥20 Hz, kovaryans
ve odom→base_link TF'si ile yayınlar; 2 s'lik sensör kesintisine dayanıklıdır (sensör başına
zaman aşımı bayrağı).

---

## 3. Labirentler

`tools/make_maze.py` DFS (recursive backtracker) + 2 döngü ile iki labirent üretir ve tüm
kısıtları **otomatik doğrular**: en kısa yol ≥15.5 m & ≥4 dönüş, ≥2 çıkmaz, ayrım, döngü,
hedef başlangıçtan görünmez (görüş hattı duvarla kesilir), sağ-el takipçinin ızgarada hedefe
ulaştığı simüle edilir. Düzen koda gömülü değildir; yalnızca dünya geometrisi tanımlanır.
Ölçüler: 8×8 hücre, hücre 1.8 m → iç alan **14.4 m** (≥12), koridor ~1.65 m (≈2× araç
genişliği), duvar yüksekliği 0.6 m (kamera/lidar üstünü tamamen kapatır). `lighting:=dim`
launch'ta ışık/ortam ışığını 0.45 ile ölçekler. Dış sınır **tam kapalıdır** (araç iç
başlangıç hücresinde doğar).

- **maze_a:** başlangıç (0.90, 0.90) kuzey, hedef (8.10, 2.70); en kısa yol 16.2 m, 4 dönüş,
  7 çıkmaz, 9 ayrım, 2 döngü.
- **maze_b:** başlangıç (0.90, 0.90), hedef (8.10, 9.90); en kısa yol 16.2 m, 4 dönüş,
  9 çıkmaz, 9 ayrım, 2 döngü.

Her labirentte kırmızı hedef + 2 çeldirici (biri kırmızıya yakın turuncu, biri mavi).

---

## 4. Otonom Keşif — en kritik tasarım kararı

Keşif yalnızca **sensör + kendi kestirimi** kullanır (labirent düzeni bilinmez). Yaklaşım:
**hücre-tabanlı sağ-el kuralı** (ızgara doğrulamasının çözülebilir bulduğu kuralın sürekli
karşılığı).

### Karşılaşılan ortam sorunu ve çözümü (bu haftanın ana mücadelesi)
WSL/llvmpipe'ta `gpu_lidar`, **iki yanı duvarla çevrili düz koridorda ÖN yönde sahte bir
"düz duvar" okuyor** (`menzil ≈ 0.85/cosθ` deseni — derinlik-render artefaktı). Kanıt:
ground-truth poz ve yön doğru (kuzey), SDF'de o noktada duvar yok, aynı yan-geometride
başlangıç hücresinde ön doğru (açık) okunuyor. Render motoru (ogre/ogre2) ve lidar sample
sayısı (181/721) sorunu değiştirmedi — ortam sınırı. **Yan (sağ/sol) okumalar güvenilirdir.**

**Çözüm — ilerleme-doğrulamalı sağ-el:** `maze_explorer` yan duvarlara güvenir; ön kısa
görünse de iki yan duvarsa (artefaktın çıktığı düz koridor) **ileri gitmeyi dener**. Araç
komşu hücreye **fiilen ilerlerse** yön açıktı; **4.5 s'de yeterince ilerleyemezse**
veya **12 s'de merkeze varamazsa** o yön geçici `blocked` işaretlenip yeniden
karar verilir. Böylece sahte ön
okuması gerçek duvardan güvenle ayrılır. Ayrıca: labirent dışına (i<0/j<0) asla gidilmez;
poz-tabanlı sürüşle yanlış yöne sonsuz sürüş engellenir; `safety_margin` ile yakın çarpışma
önlenir; hücre etiketi her onayda kestirilen poza sabitlenir (sayım kayması önlenir).

Kontrol parametreleri `config/controller.yaml`; `ros2 param set` ile çalışırken değiştirilir,
geçersiz (≤0) değerler `add_on_set_parameters_callback` ile reddedilir.

---

## 5. Görsel Hedefe Yaklaşma

Kararlı tespit (`/vision/target_detected` ≥ confirm_frames), `|offset.y| < 0.7`
ve görüntü alan payı `> 0.10` olunca durum **APPROACH**'a geçer. Alan payı
`< 0.05` olursa keşfe dönülür. Bu koşullar, duvar üstünden görünen küçük kırmızı
parçanın hedef sanılmasını engeller.
Alan payı `> 0.10` iken hedef fazla yakın kabul edilir; 5 s tutma başlatılmaz.
`/vision/target_offset` (normalize x) ile hedef merkeze alınır; ön lidar ile hedef yüzeyine
1.0 m'ye yaklaşılır. `|x| ≤ 0.1` **ve** mesafe `1.0 ± 0.25 m` koşulu **5 s** kesintisiz
sağlanınca görev tamam: araç durur, `/mission/complete=true` (latch). Çeldiricilere
yönelinmez (yalnız kırmızı). Tamamlama, değerlendiricinin gerçek hedef yüzeyi
mesafesiyle ayrıca çapraz kontrol edilir.

> Not: Bu zincirde explorer, dedektörün `PointStamped` tipli offset'ini önce yanlış tiple
> dinliyordu; düzeltilince uçtan uca çalıştı.

---

## 6. Değerlendirme (mission_evaluator)

`mission_evaluator` başarı ölçümünde ground-truth kullanır; `sensor_sim` de yalnızca
gürültülü DVL ölçümü üretmek için gerçek hızdan yararlanır. Değerlendirici zemin
temasını dışlayıp gerçek engel temaslarını sayar.
Hesaplar: görev başarısı, süre, çarpışma (debounce'lu), yol uzunluğu, füzyon/ham RMSE, son
konum hatası (yolun %'si). Çıktı: `eval_<etiket>.md/.csv` + trajektori ve hata grafikleri.
4 koşu/labirent (2 normal, 2 dim) yürütüldü. Hedefler: ≥%80 başarı, 0 çarpışma,
füzyon RMSE < ham, son hata < yolun %3'ü. `yaw0` etiketleri aynı başlangıç
konumunda farklı başlangıç yönelimini, `start2` farklı başlangıç konumunu gösterir.

### Ölçüm Sonuçları
**Tablo 1.** Her satırın ham verisi, değerlendirme özeti, iz ve hata grafiği
`docs/olcum/eval_<etiket>.{csv,md,png,_err.png}` dosyalarındadır.

| Etiket | Labirent/ışık | Başarı | Süre (s) | Çarpışma | Yol (m) | Füzyon / ham RMSE (m) | Son konum hatası (% yol) | Hedef mesafe hatası (m) |
|---|---|---|---:|---:|---:|---:|---:|---:|
| a_normal | a/normal | EVET | 56.1 | 0 | 15.04 | 0.272 / 0.509 | 0.371 (2.5%) | 0.107 |
| a_normal_yaw0 | a/normal | EVET | 58.5 | 0 | 15.80 | 0.243 / 0.430 | 0.393 (2.5%) | 0.091 |
| a_dim | a/dim | EVET | 76.3 | 3 | 16.91 | 0.361 / 0.589 | 0.722 (4.3%) | 0.153 |
| a_dim_start2 | a/dim | HAYIR | 194.2 | 4 | 43.58 | 0.328 / 1.414 | 0.688 (1.6%) | 0.410 |
| b_normal | b/normal | EVET | 60.2 | 1 | 15.87 | 0.306 / 0.706 | 0.413 (2.6%) | 0.119 |
| b_normal_yaw0 | b/normal | EVET | 60.3 | 1 | 15.84 | 0.297 / 0.614 | 0.383 (2.4%) | 0.116 |
| b_dim | b/dim | EVET | 58.2 | 0 | 15.72 | 0.303 / 0.656 | 0.481 (3.1%) | 0.083 |
| b_dim_yaw0 | b/dim | EVET | 61.5 | 0 | 15.98 | 0.288 / 0.668 | 0.432 (2.7%) | 0.087 |

Başarı **7/8 = %87,5** (≥%80 hedefi sağlandı); sürelerin tamamı 600 s altında.
Füzyon RMSE **8/8** koşuda hamdan düşüktür. **4/8** koşuda sıfır çarpışma,
**6/8** koşuda son konum hatası yolun %3'ünün altındadır. Sıfır çarpışma ve
son hata hedefleri tüm koşularda sağlanmadı. `a_dim_start2` koşusunda tamamlanma
bildirimine rağmen gerçek hedef yüzeyine uzaklık hatası 0.410 m idi; değerlendirici
bu nedenle başarısız saydı. Tablodaki başarı, keşif düğümünün bildirimi değil,
bağımsız değerlendiricinin sonucudur.

`a_dim` koşusunda DVL t=60–65 s arasında kesildi (`dropout_start:=60`);
estimator kesintiyi işaretledi ve akış dönünce ölçümü yeniden kullandı.
Çalışma sırasında `ros2 param set /maze_explorer safety_margin 0.4` kabul edildi;
`0.0` değeri “safety_margin pozitif olmali” mesajıyla reddedildi. Parametre
denemesinden sonra 0.28'e geri dönüldü.

---

## 7. Karşılaşılan Sorunlar ve Çözümleri

1. **DART'ta silindir teker traction üretmiyor** → küre teker (doğrulandı: ileri/dönüş).
2. **gpu_lidar tüm ışınları min (0.12) okuyor** (WSL d3d12 GL) → `LIBGL_ALWAYS_SOFTWARE=1`
   (llvmpipe); launch bunu ayarlar.
3. **IMU oryantasyonu mutlak değil** → manyetometre + bilinen başlangıç pozu.
4. **gpu_lidar ön-okuma artefaktı** (düz koridor) → ilerleme-doğrulamalı navigasyon (Bölüm 4).
5. **Giriş boşluğundan dışarı kaçma** → dış sınır tam kapalı + i<0/j<0 koruması.
6. **Offset topic tip uyuşmazlığı** (PoseStamped↔PointStamped) → explorer düzeltildi.
7. **Çeldiriciler fiziksel engeldi** → görsel çeldiricilerin çarpışma kutuları kaldırıldı;
   gerçek kırmızı hedefin kutusu korundu.
8. **Duvar üstünden yanlış hedef** → `offset.y≈-0.95` olan tespit, duvar mesafesiyle
   hatalı tamamlama doğuruyordu. Dikey konum ve görünür alan koşulları ile gerçek
   hedef yüzeyi ölçümü eklendi.

## 8. Tamamlanmayan / Sınırlamalar
- EKF pozisyonu mutlak referansla düzeltilmediğinden uzun keşifte kayma birikir; keşif buna
  dayanıklı (anlık lidar + ilerleme) ama yol optimalden uzun olabilir.
- Sim WSL yazılım-render'da yavaş; kamera ~5-8 Hz.
- Gerçekçi itici/hidrodinamik ve su akıntısı (opsiyonel) uygulanmadı.
- `docs/img/rviz_iz.png` gerçek/füzyon/ham yollarını gösteren değerlendirici grafiğidir;
  RViz penceresinden alınmış ekran görüntüsü değildir. WSLg RViz görüntüsü yakalanamadı.
- Kullanıcının kendi sesiyle 6–10 dakikalık demo videosu bu yazılım paketinin dışındadır;
  çekim akışı `docs/VIDEO_SENARYO.md` içindedir.

## 9. Yapay Zekâ Kullanımı
Kod ve rapor, Claude (Anthropic) yardımıyla yazıldı; tasarım kararları, hata ayıklama ve
doğrulama kullanıcı tarafından yönlendirildi.

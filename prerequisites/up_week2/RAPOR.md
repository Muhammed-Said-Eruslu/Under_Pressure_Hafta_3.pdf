# 2. Hafta Raporu: Kırmızı Hedef Tespiti

**Aday:** Muhammed Said Eruslu  |  **Ortam:** Ubuntu 22.04 (WSL2), ROS 2 Humble, Gazebo Fortress, OpenCV 4.5.4, Python 3.10

## 1. Tespit hattının veri akışı

```
Gazebo kamera (10 Hz sim) ──ros_gz_bridge──> /camera/image_raw (rgb8)
                                                    │  BEST_EFFORT, derinlik 1
                                                    v
                                          red_target_detector
   encoding kontrolü -> BGR -> HSV -> eşik (H sarmal) -> açma+kapama
   -> kontur -> alan eşiği -> alana göre sıralama -> histerezis (2/2 kare)
          │                │                    │                     │
          v                v                    v                     v
 /vision/detections  /vision/target_detected  /vision/target_offset  /vision/debug_image

target_mover ──set_pose (30 Hz, sim zamanı ← /world/up_test_world/stats)──> Gazebo: red_target
      └──> /target_mover/pose ──┐
                                v
/vision/detections + /vision/target_offset ──> detection_evaluator ──> eval_<etiket>.md/.csv
```

Tüm çıktıların zaman damgası ve `frame_id`'si girdi karesinden kopyalanır. Değerlendirici bu damgayla her kareyi o andaki hedef konumuyla eşleştirir.

## 2. Ölçüm yöntemi

- **Referans:** Hedefin bilinen konumu. `target_mover`, verdiği her konumu sim zamanıyla yayınlar. Her kare için damgasından önceki son konum alınır. Küpün 8 köşesi, SDF'ten okunan kamera modeliyle (iğne deliği, f = 554 px) görüntüye izdüşürülür. Köşeleri saran kutunun merkezi beklenen merkezdir. Doğrulama: x = -2'deki hedef için hesaplanan merkez (133.4, 249.8), ölçülen (134, 250).
- **Görünürlük:** Küp üzerindeki 27 örnek noktadan kadraj içinde olan ve kameraya giden doğrusu başka bir sabit nesneyi kesmeyenler sayılır. Hepsi görünürse TAM, hiçbiri görünmüyorsa GÖRÜNMEZ, arası KISMİ. KISMİ kareler oran hesaplarına katılmaz.
- **Kapsam:** Her aydınlatma için bir tam yol turu (≈47 s sim). Tespit durumu kararlı çıktıdır (offset yayınlandıysa "var").

## 3. Sonuçlar

| Aydınlatma / parametre | Kare (TAM/KISMİ/GÖR.) | Tespit oranı (≥ %90) | Yanlış tespit (≤ %5) | Ort. merkez hatası (≤ 10 px) | Medyan / en büyük hata | Çeldirici adayı |
|---|---|---|---|---|---|---|
| Normal / `detector.yaml` | 303 (157/70/76) | **%99.4** | **%1.3** | **0.39 px** | 0.31 / 3.65 px | 0 |
| Loş / `detector_dim.yaml` | 358 (179/83/96) | **%99.4** | **%0.0** | **0.36 px** | 0.31 / 3.65 px | 0 |
| Loş / `detector.yaml` (karşılaştırma) | 364 (181/84/99) | %51.4 | %0.0 | 28.88 px | 28.65 / 29.67 px | 0 |

- Normal ve loşta tüm hedefler sağlandı. Kısmi görünürken tespit oranı %90.0 / %95.2.
- Kaçırılan TAM kareler, hedef kadraja girdiğinde `confirm_frames = 2`'nin 1 karelik onay gecikmesinden gelir. Normaldeki tek yanlış tespit karesi (76 karede 1), hedef kaybolduktan sonraki `lost_frames = 2` gecikmesidir. Ham (filtre öncesi) tespit oranı her iki durumda %100, ham yanlış tespit oranı %0.
- **Çeldiriciler:** Turuncu küp (H ≈ 19), mavi kutu ve yeşil silindir hiçbir karede aday olmadı (eşik dışında kaldıkları için maskeye hiç girmiyorlar).
- **Gecikme:** Kare başına ortalama işleme süresi 4.6-7.2 ms, en kötü saniyenin ortalaması 32.5 ms; sınır 100 ms. Abonelik derinliği 1 olduğu için kuyruk birikmez. WSL2'de kamera ortalama 6-8 kare/s veriyor (render sınırı); WSL'in render takılması nadiren 1 s'yi aşıyor (5 ölçüm turunda 1 kez). Bu durumda detektör kural gereği kısa süreliğine "akış yok"a geçip sonraki karede devam ediyor. Etkisi ölçüm sonuçlarına dahildir. Temiz klonla tekrarlanan ölçümler: normal %98.7 / %0.0 / 0.39 px, loş %99.4 / %1.1 / 0.30 px.
- Kare kare kayıtlar: `docs/olcum/eval_*.csv`.

## 4. Eşik değerlerinin seçimi

Simülasyondan normal ve loş ışıkta kare alınıp her nesnenin HSV değerleri ölçüldü (OpenCV ölçeği H 0-179):

| Nesne | H | S | V normal | V loş |
|---|---|---|---|---|
| Kırmızı hedef (ön / yan yüz) | 0 | 255 | 97 / 178 | 48 / 89 |
| Turuncu çeldirici | 18-19 | 255 | 97 | 48 |
| Mavi kutu | 118 | 215 | 122 | 61 |
| Gri duvar / zemin | 105 / 97 | 94 / 50 | 76 / 184 | 38 / 92 |
| Arka plan (su) | 105 | 255 | 102 | 102 |

- **H ∈ [170, 179] ∪ [0, 8]:** Üst sınır kırmızı (0) ile turuncu (18) arasının ortası, iki yana ~9 birim pay. Sarmalın diğer ucu 170'ten başlar: kırmızının morumsu tonlarına pay bırakır. Ölçülen sahnede 170-179 aralığında başka nesne yok.
- **S ≥ 120:** Gri duvar (94) ve zemin (50) elenir. Hedef 255.
- **V ≥ 50 (normal), V ≥ 25 (loş):** Hedefin en karanlık yüzünün yaklaşık yarısı. Loşta H ve S değişmedi, yalnızca V yarıya indi. Bu yüzden loş dosyada sadece V alt sınırı farklıdır, kod aynıdır. Karşılaştırma satırı bunun gerekli olduğunu gösteriyor: normal parametrelerle loşta ön yüz (V = 48) eşiğin altında kalıyor, yalnızca yan yüz görülüyor ve merkez ~29 px kayıyor.
- **min_area = 150 px²:** Hedef 6 m'de ~4000 px². Kısmi kapanmada kalan ince dilimler de (ör. 963 px²) tespit edilir, tek tük pikseller elenir.
- **confirm/lost = 2:** Tek karelik gürültünün durumu değiştirmemesi için en küçük değer. Daha büyük değerler kaybolmadan sonra yanlış tespit karesi sayısını artırır.

## 5. Karşılaşılan sorunlar ve çözümler

| Sorun | Çözüm |
|---|---|
| 1. hafta launch dosyası dünya yolunu sabit kodluyordu; dahil edildiğinde 2. hafta dünyası açılamıyordu | `week1.launch.py`'a varsayılanı aynı kalan bir `world` argümanı eklendi (1. hafta davranışı değişmedi) |
| Hedefi hareket ettirmek için fizik (hız kontrolü) kullanılırsa su kaldırma kuvveti ve sapma olur | Hedef statik bırakıldı, konumu UserCommands `set_pose` servisiyle (ros_gz_bridge servis köprüsü) doğrudan verildi |
| Yolun her çalıştırmada aynı olması ve sim yavaşladığında kaymaması | `target_mover` yolu sim zamanına göre hesaplar. Sim duraklatılınca hedef de durur (test edildi) |
| İlk sürümde sim zamanı `/clock`'tan okunuyordu. Gazebo `/clock`'u her fizik adımında (1000 Hz) yayınlıyor; Python düğümü bunun için ~%80 CPU harcıyor ve WSL'de kamera çizimini yavaşlatıyordu | Sim zamanı `/world/up_test_world/stats` mesajından (~10 Hz) okunup aradaki süre gerçek saatle tamamlanıyor (`SimClock`). `target_mover` CPU kullanımı %80'den %11'e indi |
| Testler sırasında zorla kapatılan (SIGKILL) bir launch'ın Gazebo'su arka planda kaldı; iki simülasyon aynı topic'lere yayın yapınca ölçüm bozuldu | Tüm süreçler temizlenip ölçümler yeniden alındı. Normal kapanışta (Ctrl+C) tüm süreçlerin 2 s içinde kapandığı ve geride süreç kalmadığı doğrulandı |
| Sim duraklatılınca sim zamanı durduğundan akış kesintisi sim saatiyle fark edilemez | Detektörde akış takibi gerçek zamanla (`time.monotonic`) yapıldı |
| Mavi hedef denemesinde H 100-130 aralığı arka plandaki suyu (H = 105) da yakaladı | Mavi için aralık ölçüme göre daraltıldı: H 112-125. Renk değiştirirken arka planın da ölçülmesi gerektiği görüldü |
| Fortress `<fog>` etiketini render etmiyor (1. haftada doğrulanmıştı) | 2. hafta dünyasından çıkarıldı |
| `ign service` duraklatma çağrısı bir denemede zaman aşımına uğradı | Tekrar denendiğinde 0.35 s'de yanıt verdi; `--timeout` değeri artırıldı |

## 6. Tamamlanmayan / sınırlı isterler

- Tüm teknik isterler uygulandı ve yukarıdaki ölçümlerle doğrulandı.
- Sahne geometrisi basittir (düz renkli, gölgesiz, dokusuz). Gerçek su altında renk sönümü ve bulanıklık daha zordur; ölçümler bu basit sahne için geçerlidir.
- Değerlendirmedeki görünürlük hesabı engelleri eksen hizalı kutu kabul eder (silindir için yaklaşık). Bu, yalnızca TAM/KISMİ sınırına yakın birkaç karenin sınıfını etkileyebilir.
- Referans konum `target_mover`'ın komut verdiği konumdur. Komut ile render arasındaki gecikme (≤ 1/30 s) ve sim zamanı tahminindeki küçük sapma, 0.4 m/s hızda ~1 cm (~1 px) mertebesinde hataya karşılık gelir; ölçülen en büyük merkez hatası 3.65 px.

## 7. Ekran görüntüleri

| | |
|---|---|
| ![Sahne](docs/img/sahne_genel.png) Sahnenin genel görünümü (sarı: hedef yolu, beyaz: kamera görüş konisi) | ![Adımlar](docs/img/tespit_adimlari.png) Tespit hattının adımları |
| ![Tespit](docs/img/debug_tespit.png) Hedef tespit ediliyor | ![Kısmi](docs/img/kismi_kapanma_celdirici.png) Duvar arkasından kısmi çıkış; turuncu çeldirici aday değil |
| ![Mavi](docs/img/mavi_hedef_param_degisimi.png) `ros2 param set` ile mavi hedef | ![Loş](docs/img/kamera_dim.png) Loş aydınlatma (ham kamera) |

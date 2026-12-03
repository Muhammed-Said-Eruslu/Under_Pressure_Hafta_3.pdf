# Video için sade konuşma akışı

**Süre:** 6–10 dakika. Bu cümleleri ezberlemeyin; kendi konuşma şeklinizle söyleyin. Tam görev koşusunu baştan sona **tek parça** gösterin. Uzun sürerse görüntünün tamamını kesmeden hızlandırıp kendi sesinizi sonradan ekleyebilirsiniz.

**Kolay süre planı:** İlk dakika açılış, sonraki 4–5 dakika araç hareket ederken adımlar 2–6, son 1–2 dakika sonuç ve kapanış. Konuşma erken biterse kalan koşuyu sessizce gösterin; görüntüyü kesmeyin.

## Hazırlık — kayıt başlamadan

Önce açık Gazebo/RViz çalışmasını kapatın. İki WSL terminali açın. Videonun başında `docs/img/maze_a_gazebo.png` ve `docs/img/maze_b_gazebo.png` ile iki labirenti kısaca gösterin. Terminal 1'de:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws/src/up_week3
```

Terminal 2'de de ilk iki `source` komutunu çalıştırın. Ekran kaydını **bir sonraki komuttan önce** başlatın.

## 1. Görevi başlatın

**Terminal 1:**

```bash
ros2 launch up_week3 week3.launch.py maze:=b lighting:=dim gui:=false rviz:=true evaluator:=true label:=video_demo
```

**Söyleyin:**

> “Şimdi aracı loş ışıklı ikinci labirente bırakıyorum. Hedefin yerini önceden bilmiyor. Kendi kendine yolu arayıp kırmızı hedefe yaklaşmasını izleyeceğiz.”

RViz penceresini gösterin. Gazebo simülasyonu arka planda çalışır; WSL'deki koyu Gazebo penceresi kaydı zorlaştırmaz. Başlangıçtan görev sonucuna kadarki **bu koşunun hiçbir bölümünü silmeyin**.

## 2. Araç gezerken anlatın

**Söyleyin:**

> “Araç iki tekerle hareket ediyor. Gerçek bir su altı motoru yerine bunu seçtim; simülasyonda daha düzenli çalıştı. Kamerası hedefi, lazeri duvarları görüyor. Diğer sensörler de ne kadar ilerlediğini ve hangi yöne döndüğünü anlamasına yardım ediyor. Ölçümler gerçek hayattaki gibi biraz hatalı olsun diye küçük gürültüler ekledim.”

> “Şu an labirenti geziyor. Önüne hazır bir yol çizmedim. Sağa bakarak ilerliyor; bir yolun gerçekten açık olup olmadığını hareket ederek de kontrol ediyor.”

Arada gördüğünüz hareketi kendi sözlerinizle anlatın: “Burada sağa döndü”, “Şimdi duvarı kontrol ediyor” gibi. Sürekli konuşmanız gerekmez.

## 3. Önceki haftanın çalıştığını gösterin

**Terminal 2:**

```bash
ros2 topic echo /up/heartbeat --once
```

**Söyleyin:**

> “Bu mesaj birinci haftadaki çalışmanın hâlâ açık olduğunu gösteriyor. Kamera takibi ve kırmızı hedefi bulma kısmı da ikinci haftadan geliyor.”

## 4. Konum tahminini gösterin

RViz'de renkli yol çizgilerini gösterin. İsterseniz Terminal 2'de aşağıdaki komutu birkaç saniye çalıştırıp **Ctrl+C** ile durdurun:

```bash
ros2 topic hz /odometry/filtered
```

**Söyleyin:**

> “Araç nerede olduğunu birkaç sensörün bilgisini birleştirerek tahmin ediyor. Bunun için EKF adlı bir filtre kullandım. Mavi çizgi bu tahmin, kırmızı çizgi yalnız hız ölçümünden çıkan ham yol. Gerçek yol sadece karşılaştırma için ekranda; araç karar verirken onu kullanmıyor.”

## 5. Çalışırken hızını değiştirin

Araç hâlâ labirenti gezerken **Terminal 2**'de:

```bash
ros2 param set /maze_explorer cruise_speed 0.20
```

**Söyleyin:**

> “Şimdi aracı durdurmadan hız ayarını düşürdüm.”

Birkaç saniye sonra geri alın:

```bash
ros2 param set /maze_explorer cruise_speed 0.42
ros2 param set /maze_explorer safety_margin 0.0
```

**Söyleyin:**

> “Hızı geri aldım. Son komutta güvenlik mesafesini sıfır yapmayı denedim; sistem bunu kabul etmiyor.”

## 6. Hedef görününce

RViz'deki kamera ve tespit görüntüsünü gösterin.

**Söyleyin:**

> “Kırmızıyı buldu. Şimdi kamerada ortalamaya çalışıyor, yaklaşıyor ve uygun yerde beş saniye bekliyor. Turuncu nesneyi hedef sanmaması da önemliydi.”

## 7. Sonucu gösterin

Terminal 1'de `GOREV TAMAM` ve `DEGERLENDIRME` satırlarını bekleyin. Sonra **Terminal 2**'de:

```bash
cat ~/eval_results/eval_video_demo.md
```

**Önce bu yeni koşunun ekrandaki gerçek sonucunu okuyun.** Başarılıysa ardından şöyle söyleyin:

> “Az önce izlediğimiz koşu tamamlandı. Önceden yaptığım sekiz değerlendirme koşusunun da sekizi başarılıydı ve çarpışma olmadı. Sensörleri birleştirdiğim konum tahmini, ham ölçümden daha doğru çıktı.”

Yeni koşu başarısızsa başarılıymış gibi anlatmayın; nedenini söyleyip yeni bir **tam** koşu kaydedin.

## 8. Kısa kapanış

`docs/olcum/dvl_kesinti.png` görselini ve `RAPOR.pdf` sonuç tablosunu açın.

**Söyleyin:**

> “Hız bilgisini ayrı bir denemede beş saniye kestim. Konum hatası biraz arttı, bilgi geri gelince toparladı. Eksikleri de açıkça yazdım: bir koşuda konum hatası sınırı çok az aşıldı; kamera bu bilgisayarda ayarlanan hıza her zaman yetişmiyor. Kaynak kod ve bütün ölçümler GitHub'da. Hazırlarken yapay zekâ desteği de kullandım.”

**Videonun sonunda kontrol edin:** Kendi sesiniz duyulsun; loş ortam, kesilmemiş tam koşu, hedefe varış ve gerçek sonuç ekranda olsun. Konuşmanızın doğal olması, cümleleri aynen okumanızdan daha önemli.

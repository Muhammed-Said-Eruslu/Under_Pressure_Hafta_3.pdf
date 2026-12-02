# up_week3 — son durum (2026-12-03)

ROS 2 Humble + Gazebo Fortress/DART, WSL Ubuntu-22.04.
Proje: `~/ros2_ws/src/up_week3`.
Komutlarda `wsl.exe -d Ubuntu-22.04 bash -c "..."` kullanılır;
her terminalde `/opt/ros/humble/setup.bash` ve `~/ros2_ws/install/setup.bash` source edilir.

## Doğrulama

- İki 8×8 labirent ve normal/dim ışıkta, ikişer başlangıç pozu ile **8** değerlendirme
  koşusu yapıldı. Sonuçlar `docs/olcum/eval_*.{md,csv,png}` ve `RAPOR.md` Tablo 1'dedir.
- **7/8 başarı (%87,5)**; tüm süreler <600 s; tüm koşularda füzyon RMSE < ham RMSE.
  Sıfır çarpışma 4/8, son konum hatası <%3 yol 6/8. Sınırlar raporda açıklandı.
- Farklı konumdan `a_dim_start2` tamamlanma bildirdi, fakat değerlendirici gerçek
  hedef yüzeyi hatasını 0.410 m ölçtü; **başarısız** sayıldı. 4 gerçek engel teması var.
- Değerlendirici zemin ve aracın kendisiyle teması çarpışma saymıyor; bu,
  ilk 17 çarpışmalık yanlış sayımın nedeniydi.
- `a_dim` DVL kesintisi t=60–65 s doğrulandı. Çalışma anında safety_margin 0.4
  kabul edildi, 0.0 reddedildi, değer 0.28'e geri döndürüldü.
- `python3 -m flake8 --max-line-length 99 up_week3 tools` temiz.

## Uygulama notları

- WSL/llvmpipe `gpu_lidar` ön yönde sahte duvar okuyabiliyor; ilerleme doğrulamalı
  sağ el keşfi yan okumalar ve fiili hareketle duvarı ayırıyor.
- DART hareketi küre teker diff-drive. `LIBGL_ALWAYS_SOFTWARE=1` gereklidir.
- EKF IMU gyro + manyetometre mutlak yaw + gürültülü/bias'lı DVL kullanır.
- Dedektör `/vision/target_offset` için `PointStamped` yayınlar; explorer aynı tipi dinler.
- Görsel çeldiriciler çarpışma oluşturmaz; kırmızı hedefin kutusu korunur.
- Bağımsız değerlendirici `/mission/complete` yanında gerçek hedef toleransını kontrol eder.

## Teslim eksikleri / kullanıcı işi

- `docs/img/rviz_iz.png` karşılaştırmalı iz **grafiğidir**, RViz ekran görüntüsü değildir.
  WSLg RViz yakalama başarısız oldu. Labirent A/B ve kamera görüntüleri hazır.
- Kullanıcının kendi anlatımıyla 6–10 dk demo videosu çekilmeli;
  akış `docs/VIDEO_SENARYO.md` içindedir.
- Git deposunda uzak adres yok; bu yüzden push ve repo bağlantısı yapılamaz.

## Komutlar

```bash
cd ~/ros2_ws
colcon build --packages-select up_week3
cd src/up_week3
python3 tools/make_maze.py worlds
python3 -m flake8 --max-line-length 99 up_week3 tools
bash tools/run_mission.sh a normal a_normal 800
ros2 launch up_week3 week3.launch.py maze:=a gui:=true rviz:=true
```

WSL süreç temizliğinde `pkill -f "[i]gn gazebo"` gibi bracket kalıbı kullanılır.

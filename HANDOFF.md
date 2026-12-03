# up_week3 — teslim durumu (2026-12-04)

Ortam: WSL Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress/DART.
Proje: `~/ros2_ws/src/up_week3`. Windows'tan `wsl.exe -d Ubuntu-22.04 bash -c '...'`
kullan; `bash -lc` ortam yolunu bozuyor. Her terminalde önce
`source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash`.

## Tamamlanan kanıtlar

- `bash tools/run_delivery_matrix.sh` ile A/B × normal/loş × kuzey/yaw0 son matrisi:
  **8/8 görev başarısı, 0 fiziksel temas**, 8/8 koşuda füzyon RMSE < ham RMSE.
  Süreler 53,7–67,7 sim s. Ham dosyalar `docs/olcum/eval_*_delivery.*`,
  özet `docs/olcum/teslim_ozet.md`, yorum ve tablo `RAPOR.md` içindedir.
- Son konum hatası 7/8 koşuda kat edilen yolun <%3'ü; B/loş/kuzey %3,02.
  `RAPOR.md` bunu ve artık DVL bias sürüklenmesini açıklıyor.
- Ayrı 5 s DVL kesintisi: `docs/olcum/dvl_kesinti.{md,csv,png}`.
  EKF ortalama hata önce/sırasında/sonrasında 0,191/0,248/0,190 m.
- Canlı `cruise_speed` 0,42→0,20 komut etkisi, `safety_margin=0` ret:
  `docs/olcum/param_etki.txt`.
- Gerçek Gazebo A/B, hedef kamera ve RViz görüntüleri `docs/img/` içinde.
  Turuncu çeldirici karesi ve `target_detected=false` kanıtı da oradadır.
- `RAPOR.pdf` üç sayfadır; PDF sayfaları görsel kontrol edildi.
- GitHub `main` ve `teslim-hafta3-final` etiketi açık depoya gönderildi:
  `https://github.com/Muhammed-Said-Eruslu/Under_Pressure_Hafta_3.pdf`.
- 4 Aralık GUI/metin güncellemesi `teslim-hafta3-gui-fix` etiketindedir;
  önceki teslim etiketi değiştirilmedi.
- `pytest.ini` ayrı paketlerin `prerequisites/` kaynak kopyalarını Week3 test
  toplamasından çıkarır. Week1/2 kaynakları bu depoda bağımsız paket olarak bulunur.
- 4 Aralık GUI düzeltmesi: iki dünyanın üreticisine üstten Gazebo kamerası eklendi.
  Canlı B/loş penceresinde labirentin tamamı görünür; görev de yeniden tamamlandı:
  `docs/olcum/eval_b_dim_gui_fix.*`, 58,8 sim s, 0 temas, RMSE 0,307 < 0,328 m.
  Bu ek koşunun son konum oranı %3,1; eski sınır sorunu çözülmüş sayılmaz.
- Video için sade, sıralı metin `docs/VIDEO_KONUSMA_METNI.md` içindedir.

## Açık sınırlar

- Adayın kendi sesiyle 6–10 dakikalık kesintisiz demo videosu **çekilmedi**.
  Çekim akışı `docs/VIDEO_SENARYO.md` içindedir. Bu iş aday tarafından yapılmalı.
- Kamera 10 Hz yapılandırılmıştır; WSL yazılım render'ında fiili hız çoğunlukla
  4–9 FPS. Dış çevrede açık kapı yok; araç tek iç başlangıç hücresinde doğar.
- Canlı WSL Gazebo arayüzü loş sahnede hâlâ koyu render edebiliyor. Dünya
  genel görünümü artık üstten açılır; video koşusunda `gui:=false rviz:=true`
  kullanmak daha okunaklıdır. Gazebo sunucusu bu modda çalışmayı sürdürür.
- DVL kesintili keşif stres sürüşünde temaslar gözlendi; sekiz standart koşudan
  ayrıdır. Tam uygunluk denetimi `docs/UYGUNLUK_DENETIMI.md` içindedir.

## Tekrar çalıştırma

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select up_week3
source install/setup.bash
cd src/up_week3
python3 -m flake8 --max-line-length 99 up_week3 tools
bash tools/run_mission.sh b dim video_demo 800
```

WSL süreç temizliğinde `pkill -f '[i]gn gazebo'` gibi bracket kalıbı kullan.

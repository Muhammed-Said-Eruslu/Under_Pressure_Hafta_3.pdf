# DVL kesintisi: bagimsiz konum hatasi olcumu

`dropout_start:=35`, `dropout_dur:=5`; zaman Gazebo sim saniyesidir. Ground truth yalniz bu olcum dugumunde kullanilir.

| Pencere | Ornek | EKF hata ort. (m) | Ham hata ort. (m) |
|---|---:|---:|---:|
| Kesinti oncesi (30–35 s) | 238 | 0.191 | 0.330 |
| DVL yok (35–40 s) | 239 | 0.248 | 0.580 |
| DVL geri geldi (40–45 s) | 238 | 0.190 | 0.811 |

# autonomus-drone

Simulasi drone balap yang terbang otomatis melewati gate, memakai satu kamera depan.

ROS 2 Jazzy · Gazebo Harmonic · PX4 v1.18.0 SITL (x500) · YOLO-pose. Semuanya di dalam container.

## Cara kerja

```
kamera Gazebo -> gate_detector (YOLO-pose: 4 sudut gate -> posisi 3D)
              -> gate_mapper   (gabungkan banyak pengamatan jadi peta gate)
              -> racer         (lintasan minimum-jerk, setpoint offboard) -> PX4 -> Gazebo
                 referee       (menilai dari posisi asli drone di Gazebo)
```

- Drone **tidak diberi posisi gate**. Yang diketahui hanya jumlah gate per lap dan ukuran lubangnya (1,5 m).
- Lap pertama: gate terdekat di depan. Lap berikutnya: urutan yang sama seperti lap pertama.
- Posisi drone sendiri berasal dari EKF PX4 (GPS + IMU simulasi).

## Pemakaian

```bash
./dronectl rebuild            # sekali: membuat image (PX4 dikompilasi)
./dronectl build              # sekali, dan setiap menambah file di ws/src

./dronectl sim                # terminal 1: Gazebo + PX4
./dronectl race               # terminal 2: mulai lomba dengan kamera
./dronectl view               # opsional: kamera drone + hasil deteksi
```

Setelah lomba selesai, matikan `sim` dengan Ctrl+C dan jalankan lagi supaya drone kembali ke garis start.

| Argumen `race` | Default | Arti |
|---|---|---|
| `vision:=false` | `true` | posisi gate dari file, tanpa kamera (untuk mencari masalah) |
| `speed:=4.0` | `3.0` | kecepatan jelajah, m/s |
| `max_accel:=6.0` | `5.0` | batas percepatan lintasan, m/s² |
| `laps:=2` | `1` | jumlah lap |

`./dronectl trial speed:=4.0` menjalankan satu lomba penuh tanpa jendela lalu mencetak nilainya.
Batas waktunya 90 detik; ubah dengan `TRIAL_TIMEOUT=150 ./dronectl trial laps:=3`.

Arti nilai wasit: `offset` = jarak dari tengah gate (kanan, atas); `sisa ruang` = jarak ujung baling-baling
ke bingkai. Sisa ruang negatif berarti drone kemungkinan menyenggol bingkai.

## Hasil uji

Hanya dengan kamera, dinilai wasit dari posisi asli drone (22 Desember 2026):

| Lintasan | `speed` | `max_accel` | Uji | Gate lolos | Sisa ruang minimal |
|---|---|---|---|---|---|
| oval | 3 | 5 | 1 | 6/6 | 0,24 m |
| oval, 2 lap | 4 | 5 | 1 | 12/12 | 0,19 m |
| oval | 5 | 6 | 1 | 6/6 | 0,12 m |
| oval | 7 | 8 | 1 | 6/6 | **-0,07 m** (kemungkinan menyenggol) |
| slalom | 3 | 5 | 1 | 7/7 | 0,30 m |
| slalom | 4 | 5 | 3 | 21/21 | 0,18 m |
| slalom | 5 | 6 | 1 | 7/7 | 0,19 m |
| slalom | 7 | 8 | 1 | 7/7 | 0,12 m |

Model YOLO: mAP50 sudut 0,974 pada 240 gambar dari world yang tidak ikut dilatih; 11-13 ms per gambar di RTX 3050.

## Belum ada

- Menghindari obstacle selain gate (tiang, dinding). Jalur antar gate dianggap kosong.
- Terbang tanpa GPS.

## Mengubah lintasan

Ada dua lintasan: `oval` (default) dan `slalom` (lebih sulit). Edit file di `ws/src/drone_racing/config/`, atau buat `track_<nama>.yaml` lalu jalankan
`./dronectl build` dan tambahkan `track:=<nama>` pada `sim` **dan** `race`. World Gazebo dibuat otomatis dari file itu.
Jarak antar gate minimal 3 m, dan gate berikutnya harus kelihatan setelah melewati gate sebelumnya.

## Melatih ulang YOLO

```bash
./dronectl dataset            # gambar + label otomatis dari world acak -> data/gates
./dronectl train              # -> models/gate_pose.pt
```

Perlu dilakukan ulang jika bentuk, warna, atau ukuran gate berubah.

## Isi folder

| Path | Isi |
|---|---|
| `dronectl` | launcher |
| `docker/` | image dan environment container |
| `sim/models/x500_racer` | drone x500 + kamera FPV |
| `ws/src/drone_racing` | semua node ROS 2, config, launch, test |
| `training/train.py` | pelatihan YOLO |
| `models/gate_pose.pt` | bobot hasil latihan |

## Catatan

- Koordinat di semua kode: ENU. NED milik PX4 hanya muncul di `geometry.py` dan saat kirim/terima pesan PX4.
- `config/camera.yaml` harus sama dengan `sim/models/x500_racer/model.sdf`; ada test yang memeriksanya.
- World ada di Jakarta karena deklinasi magnetnya hampir nol. Di lokasi bawaan PX4 (Zurich), arah hadap
  PX4 meleset 6 derajat dari Gazebo.
- Versi PX4 dan branch `px4_msgs` di `docker/Dockerfile` harus sepasang.
- Ultralytics YOLO berlisensi AGPL-3.0. Perhatikan jika proyek ini nanti dipublikasikan atau dijual.

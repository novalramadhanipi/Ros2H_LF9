# Line Follower Unicorn: Simulasi ROS 2 + Gazebo
 
Simulasi robot *line follower* berbentuk unicorn 🦄 yang mengikuti garis hitam di lantai putih
memakai **array 7 sensor IR**. Proyek kelompok ini berjalan di **ROS 2 Humble + Gazebo Classic 11**
di dalam **Docker**, sehingga seluruh anggota tim memakai lingkungan yang sama, apa pun versi
Ubuntu/Windows yang dipakai.
 
## Daftar isi
 
1. [Fitur utama](#fitur-utama)
2. [Mulai cepat](#mulai-cepat)
3. [Cara kerja sistem](#cara-kerja-sistem)
4. [Struktur repositori](#struktur-repositori)
5. [Spesifikasi robot](#spesifikasi-robot)
6. [Algoritma kontrol](#algoritma-kontrol)
7. [Lintasan (world)](#lintasan-world)
8. [Persiapan lingkungan](#persiapan-lingkungan)
9. [Menjalankan simulasi (langkah demi langkah)](#menjalankan-simulasi)
10. [Konfigurasi dan tuning](#konfigurasi-dan-tuning)
11. [Topik ROS](#topik-ros)
12. [Memakai GPU (opsional)](#memakai-gpu-opsional)
13. [Alur kerja git tim](#alur-kerja-git-tim)
14. [Masalah umum](#masalah-umum)
 
---
 
## Fitur utama
 
- Robot *differential drive* dengan model URDF lengkap (bodi, roda, tanduk, surai, lampu).
- **7 sensor IR** memakai plugin bawaan Gazebo `libgazebo_ros_ray_sensor`, mengeluarkan pesan
  `sensor_msgs/LaserScan` (50 Hz).
- Kontrol **PD** berbasis *weighted centroid* dari 7 sensor, dengan **state machine**
  (`FOLLOW`, `COAST`, `SEARCH`, `REACQUIRE`, `FINISHED`) untuk menangani garis yang hilang.
- Robot **berhenti otomatis** di area finish (dideteksi lewat `/odom`).
- Dua pilihan lintasan: lintasan utama dari `line_track_gz.sdf` dan lintasan "Race 3" yang
  dibuat secara parametrik oleh skrip Python.
- Lingkungan Docker siap pakai, mendukung **Linux (X11)** dan **Windows + WSL2 (WSLg)**,
  dengan opsi percepatan GPU.
 
## Mulai cepat
 
Sudah punya Docker? Cukup empat perintah. Panduan lengkap dan penjelasannya ada di
[Menjalankan simulasi](#menjalankan-simulasi).
 
```bash
git clone https://github.com/novalramadhanipi/Ros2H_LF9.git lf_ws && cd lf_ws
./docker/build_image.sh         # sekali saja (unduhan beberapa GB)
./docker/run_humble.sh          # masuk ke container
./docker/start_simulation.sh    # DI DALAM container: buat lintasan, build, jalankan simulasi
```
 
Jendela Gazebo akan terbuka, robot unicorn muncul di garis start, lalu mengikuti garis sampai
finish dan berhenti sendiri. Belum punya Docker? Lihat [Persiapan lingkungan](#persiapan-lingkungan).
 
## Cara kerja sistem
 
```
                    ┌────────────────────── Gazebo Classic ──────────────────────┐
 line_track_gz.world│  Lantai putih (laser_retro=100) + garis hitam (laser_retro=10)│
                    │                                                              │
                    │  Robot lf_robot                                              │
                    │   ├─ 7 × sensor IR (ray) ──► /ir/ir_0 … /ir/ir_6  (LaserScan)│
                    │   └─ diff_drive plugin   ◄── /cmd_vel   (Twist)              │
                    │                          ──► /odom      (Odometry)           │
                    └──────────────────────────────────────────────────────────────┘
                                   │ intensities                ▲ cmd_vel
                                   ▼                            │
                            ┌──────────────── ir_follower.py ───────────────┐
                            │ centroid garis → error → PD → state machine   │
                            └───────────────────────────────────────────────┘
```
 
Sensor IR di Gazebo Classic hanya bereaksi pada geometri **collision**. Karena itu garis
hitam diberi collision dengan reflektivitas rendah (`laser_retro=10`) dan lantai putih diberi
reflektivitas tinggi (`laser_retro=100`). Nilai ini terbaca sebagai `intensities` pada pesan
`LaserScan`, dan itulah yang dipakai program kontrol untuk membedakan garis dari lantai.
 
## Struktur repositori
 
```
Ros2H_LF9/
├── README.md
├── line_track_gz.sdf              # Lintasan utama (format Gazebo Sim, SDF 1.8) – sumber asli
├── docker/
│   ├── Dockerfile                 # Image: ROS 2 Humble desktop + Gazebo + dependensi Python
│   ├── build_image.sh             # Membangun image  lf_humble:siap
│   ├── run_humble.sh              # Membuka container (CPU/software rendering)
│   ├── run_humble_gpu.sh          # Membuka container dengan GPU
│   ├── enter_container.sh         # Masuk ke container yang sudah berjalan (terminal tambahan)
│   └── start_simulation.sh        # (di dalam container) generate lintasan → build → launch
└── src/                           # Paket ROS 2 "line_follower_sim" (ament_cmake)
    ├── CMakeLists.txt
    ├── package.xml
    ├── launch/
    │   └── spawn_robot.launch.py  # Gazebo + robot_state_publisher + spawn robot + ir_follower
    ├── scripts/
    │   └── ir_follower.py         # Node kontrol line follower (PD + state machine)
    ├── urdf/
    │   ├── lf_robot.urdf          # Model robot (7 sensor IR + diff drive)
    │   └── tambah_ir.py           # Skrip pembantu: mengganti kamera dengan array sensor IR
    └── worlds/
        ├── convert_line_track_sdf.py   # SDF 1.8 (Gazebo Sim) → world Gazebo Classic + metadata
        ├── make_track_image.py         # Generator lintasan "Race 3" (parametrik) + laporan validasi
        ├── rute3_route_validation.md   # Laporan validasi lintasan Race 3
        └── rute3_*.png / .webp, rute_lintasan.png   # Gambar referensi dan hasil rute
```
 
File berikut **dibuat otomatis** (ada di `.gitignore`, jangan di-commit):
`build/`, `install/`, `log/`, `src/worlds/line_track_gz.world`,
`src/worlds/line_track_gz_meta.json`, `src/worlds/lf_world_race3.world`,
`src/worlds/rute3_track.obj`, `src/worlds/track_meta.json`, serta gambar mask/skeleton/preview.
 
## Spesifikasi robot
 
| Item | Nilai |
|---|---|
| Penggerak | Differential drive (`libgazebo_ros_diff_drive.so`, 100 Hz) |
| Jarak antar roda penggerak | 0,182 m |
| Diameter roda | 0,078 m |
| Torsi roda maksimum | 3,0 N·m |
| Perintah gerak | `/cmd_vel` (`geometry_msgs/Twist`) |
| Odometri | `/odom` (`nav_msgs/Odometry`) + TF |
| Sensor garis | 7 sensor IR (ray, 1 sampel), `0,001 – 0,05 m`, 50 Hz |
| Posisi sensor | 0,10 m di depan pusat bodi, 0,0273 m di bawah `base_link` |
| Jarak antar sensor | 0,0233 m (total lebar array ±6,99 cm ≈ 14 cm) |
| Footprint bodi (collision) | 26 cm × 15,6 cm |
 
Penomoran sensor: `ir_0` paling **kanan** (y negatif) sampai `ir_6` paling **kiri** (y positif),
sedangkan `ir_3` berada di tengah robot.
 
## Algoritma kontrol
 
Seluruh logika ada di `src/scripts/ir_follower.py` (node `ir_follower`, berjalan 50 Hz).
 
**1. Menghitung posisi garis.** Tiap sensor diberi bobot dari intensitasnya:
 
```
bobot_i = (threshold − intensitas_i) / threshold      (dibatasi 0 … 1)
posisi  = Σ(bobot_i · y_i) / Σ(bobot_i)               # y_i = posisi lateral sensor (m)
error   = posisi / (lebar array / 2)                  # dinormalisasi ke −1 … +1
```
 
Intensitas rendah (≈10) berarti permukaan hitam. Jika tidak ada pantulan yang valid, sensor
dianggap melihat lantai terang (100).
 
**2. Kontrol PD.** Error ditapis dengan low-pass filter (`alpha`), lalu:
 
```
putar (angular.z) = kp · error + kd · d(error)/dt        (dibatasi ±max_turn)
maju  (linear.x)  = speed · (1 − slow_gain · |error|)    # melambat saat tikungan
```
 
Jika 6 atau lebih sensor melihat garis sekaligus (persimpangan atau garis lebar), robot lurus
dengan setengah kecepatan.
 
**3. State machine.**
 
| State | Kondisi | Perilaku |
|---|---|---|
| `FOLLOW` | Garis terlihat | Kontrol PD normal |
| `COAST` | Garis hilang < `lost_grace` (0,25 s) | Maju pelan, mempertahankan arah putar terakhir |
| `SEARCH` | Garis hilang lebih lama | Berputar di tempat ke sisi terakhir garis terlihat; balik arah tiap 1,5 s |
| `REACQUIRE` | Garis baru ditemukan lagi | Maju sangat pelan (`reacquire_speed`) selama `reacquire_time` agar stabil |
| `FINISHED` | Posisi `/odom` masuk kotak finish | Robot berhenti. Reset otomatis jika robot dipindahkan jauh dari finish |
 
Node juga **berhenti dengan aman** jika belum ada data sensor, atau jika data sensor terlambat
lebih dari 0,5 s. Setiap ±0,5 detik tercetak log berupa pola sensor, contohnya:
 
```
FOLLOW [...###..]  error=+0.12  bobot=2.10  maju=0.385  putar=+0.37
```
 
(`#` = sensor yang melihat garis, urutan dari kiri `ir_6` ke kanan `ir_0`.)
 
## Lintasan (world)
 
Launch file memiliki argumen `world` dan memilih metadata (posisi spawn dan finish) sesuai dunia.
 
### 1. Lintasan utama: `line_track_gz.world` (default)
 
- Sumber: `line_track_gz.sdf` di root repo (format **Gazebo Sim / SDF 1.8**, tidak bisa dibuka
  langsung di Gazebo Classic).
- `src/worlds/convert_line_track_sdf.py` membuat salinan yang kompatibel dengan Gazebo Classic:
  SDF versi 1.6, plugin `gz-sim` dihapus, setiap segmen garis diberi **collision**
  (`laser_retro=10`), lantai diberi `laser_retro=100`, serta menulis `line_track_gz_meta.json`
  (pose spawn dan finish). File asli **tidak diubah**.
- Karakteristik hasil konversi: lantai 14 × 14 m, garis hitam lebar **4 cm**,
  panjang lintasan ±**36,9 m**, ±750 segmen collision. Robot di-*spawn* di dekat
  `(2,83; −2,28)` menghadap ke arah −x, dan finish di sekitar `(2,78; −0,92)`.
 
### 2. Lintasan Race 3: `lf_world_race3.world`
 
- Gambar rute asli `rute3_reference.webp` berbentuk zigzag seperti simbol resistor dengan
  tikungan hampir 180°, sehingga tidak dapat diikuti robot. `src/worlds/make_track_image.py`
  membuat lintasan baru yang bisa dilalui: **satu jalur terbuka dari START ke FINISH**
  dengan urutan: lurus awal → *chicane* lebar → gelombang landai → *hairpin* lebar (R = 0,85 m)
  → turunan S panjang → lurus finish.
- Spesifikasi: lebar garis 3 cm, tinggi 2 mm, panjang ±12,74 m, radius tikungan minimum
  ±0,57 m, jarak minimum antar-jalur tak berurutan ±1,69 m.
- Hasil generate: `rute3_route.png`, `rute3_route_annotated.png`, `rute3_track.obj`,
  `lf_world_race3.world`, `track_meta.json`, dan `rute3_route_validation.md`
  (laporan validasi geometri, keselarasan sensor, dan uji Gazebo).
- Menjalankannya:
 
  ```bash
  ros2 launch line_follower_sim spawn_robot.launch.py world:=lf_world_race3.world
  ```
 
> **Catatan:** laporan `rute3_route_validation.md` diuji dengan parameter kontrol lama
> (`kp=2.0`, `kd=0.05`, `speed=0.5`, …). Nilai default di `spawn_robot.launch.py` saat ini berbeda
> (lihat tabel parameter di bawah), jadi jalankan ulang uji bila ingin memakai hasilnya sebagai acuan.
 
## Persiapan lingkungan
 
### 1. Pasang Docker
 
**Ubuntu 22.04 / 24.04 biasa (bukan WSL):**
 
```bash
sudo apt update
sudo apt install -y ca-certificates curl x11-xserver-utils
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo ${UBUNTU_CODENAME:-$VERSION_CODENAME}) stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt update
sudo apt install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker $USER
```
 
Lalu **keluar dari sesi dan masuk lagi** (atau restart), kemudian tes:
`docker run --rm hello-world`. Panduan resmi: <https://docs.docker.com/engine/install/ubuntu/>
 
**Windows + WSL (Ubuntu di WSL):**
 
1. Pasang Docker Desktop di Windows.
2. Docker Desktop → Settings → Resources → WSL Integration: aktifkan untuk distro Ubuntu kamu.
3. Di terminal WSL: `docker run --rm hello-world`.
4. Simpan repositori di dalam WSL (misalnya `~/`), **bukan** di `/mnt/c/...`.
 
### 2. Ambil kode
 
```bash
git clone https://github.com/novalramadhanipi/Ros2H_LF9.git lf_ws
cd lf_ws
```
 
### 3. Bangun image (unduhan beberapa GB, hanya sekali)
 
```bash
./docker/build_image.sh
```
 
Image bernama `lf_humble:siap`. Jalankan ulang perintah ini hanya jika `Dockerfile` berubah.
 
## Menjalankan simulasi
 
Panduan ini ditulis supaya siapa pun bisa mensimulasikan sendiri dari nol. Pastikan
[Persiapan lingkungan](#persiapan-lingkungan) selesai: Docker berjalan (`docker run --rm hello-world`
berhasil) dan image sudah dibangun (`docker images | grep lf_humble` menampilkan `lf_humble  siap`).
 
### Langkah demi langkah
 
**Langkah 1. Buka terminal di folder repo.**
 
```bash
cd lf_ws        # folder hasil git clone
```
 
Di Windows, gunakan terminal **WSL (Ubuntu)** dan pastikan repo berada di dalam WSL (misalnya `~/lf_ws`).
 
**Langkah 2. Masuk ke container.**
 
```bash
./docker/run_humble.sh
```
 
Skrip akan mendeteksi sistemmu (`Terdeteksi WSL (WSLg)` atau `Terdeteksi Linux biasa (X11)`),
lalu membuka shell di dalam container pada folder `/ws`. Folder repo di komputermu otomatis
terhubung ke `/ws`, jadi file yang kamu edit di komputer langsung terlihat di container.
 
**Langkah 3. Jalankan simulasi.** Di dalam container:
 
```bash
./docker/start_simulation.sh
```
 
Skrip ini menjalankan empat tahap dan menampilkan penandanya di terminal:
 
| Penanda | Yang terjadi |
|---|---|
| `[1/3] Generating image-based race track` | Membuat lintasan Race 3 (world, mesh, metadata, laporan validasi) |
| `[1b/3] Converting line_track_gz.sdf ...` | Mengonversi lintasan utama ke world Gazebo Classic |
| `[2/3] ...` | `colcon build --symlink-install` membangun paket `line_follower_sim` |
| `[3/3] ...` | `ros2 launch line_follower_sim spawn_robot.launch.py` membuka Gazebo dan memulai robot |
 
**Langkah 4. Amati simulasi.**
 
1. Jendela **Gazebo** terbuka dengan lantai putih dan garis hitam.
2. Robot unicorn muncul tepat di atas garis start.
3. Setelah jeda **10 detik** (menunggu plugin sensor selesai dimuat), robot mulai bergerak.
4. Terminal menampilkan log kontrol setiap ±0,5 detik, misalnya:
 
   ```
   FOLLOW [...###..]  error=+0.12  bobot=2.10  maju=0.385  putar=+0.37
   ```
 
   `#` adalah sensor yang melihat garis (urutan dari kiri `ir_6` ke kanan `ir_0`),
   `error` adalah posisi garis terhadap tengah robot (−1 kiri … +1 kanan), dan `FOLLOW`
   adalah state saat ini.
 
**Langkah 5. Pastikan berhasil.** Simulasi sukses jika robot melewati seluruh lintasan dan
terminal mencetak:
 
```
FINISH tercapai di (x, y) dalam NN.N s - robot berhenti
```
 
Setelah itu robot diam di kotak finish (state `FINISHED`) dan waktu tempuh tercatat di log.
 
**Langkah 6. Hentikan simulasi.**
 
- Tekan `Ctrl+C` di terminal tempat `start_simulation.sh` berjalan.
- Ketik `exit` untuk keluar dari container. Container dihapus otomatis, tetapi seluruh file
  repo (termasuk hasil `build/` dan `install/`) tetap ada di komputermu.
 
**Langkah 7. Jalankan lagi.** Setelah pertama kali, tidak perlu membuat ulang lintasan atau build:
 
```bash
./docker/run_humble.sh
# di dalam container:
cd /ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch line_follower_sim spawn_robot.launch.py
```
 
Untuk mengulang dari garis start **tanpa menutup Gazebo**, pilih menu **Edit → Reset Model Poses**
di Gazebo. Node otomatis kembali mencari garis. Jika robot berperilaku aneh setelah reset,
hentikan dan jalankan ulang launch.
 
### Cek cepat bahwa semuanya berjalan
 
Buka terminal baru di komputermu (jangan di dalam container), lalu:
 
```bash
./docker/enter_container.sh
ros2 node list                                 # harus ada /ir_follower
ros2 topic list                                # harus ada /ir/ir_0 … /ir/ir_6, /cmd_vel, /odom
ros2 topic echo /ir/ir_3 --field intensities   # ≈100 di lantai putih, ≈10 di atas garis
```
 
### Opsi menjalankan
 
```bash
ros2 launch line_follower_sim spawn_robot.launch.py                            # default
ros2 launch line_follower_sim spawn_robot.launch.py gui:=false                 # tanpa jendela Gazebo
ros2 launch line_follower_sim spawn_robot.launch.py world:=lf_world_race3.world
```
 
| Argumen | Default | Fungsi |
|---|---|---|
| `gui` | `true` | `false` = hanya server Gazebo (lebih ringan, cocok untuk uji otomatis) |
| `world` | `line_track_gz.world` | Nama file world di folder `src/worlds` |
 
Dengan `gui:=false` kamu tidak melihat robot, tetapi tetap bisa memastikan hasilnya lewat log
`FINISH tercapai ...` di terminal.
 
> Setelah membuat ulang world atau metadata (menjalankan generator lagi), jalankan
> `colcon build --symlink-install` sekali lagi supaya file baru ikut terpasang ke `install/`.
 
Kalau Gazebo terasa berat di laptop tanpa GPU, pastikan `<visualize>false</visualize>` pada
sensor IR di `src/urdf/lf_robot.urdf` (sudah `false` secara default; ubah menjadi `true` hanya
bila ingin melihat sinar sensor, dan jangan di-commit).
 
### Eksperimen yang bisa dicoba
 
**A. Mengubah perilaku robot saat simulasi berjalan.** Di terminal kedua
(`./docker/enter_container.sh`):
 
```bash
ros2 param set /ir_follower speed 0.25     # lebih lambat
ros2 param set /ir_follower kp 2.0         # belokan lebih halus
```
 
Amati bagaimana pola log dan gerakan robot berubah. Nilai kembali ke default saat launch dijalankan ulang.
 
**B. Mengubah nilai default.** Edit blok `parameters` di `src/launch/spawn_robot.launch.py`
(lihat [Konfigurasi dan tuning](#konfigurasi-dan-tuning)), simpan, lalu hentikan dan jalankan ulang launch.
Kamu bisa mengedit file dari komputer dengan editor apa pun karena repo terhubung ke `/ws`.
 
**C. Mengubah algoritma kontrol.** Edit `src/scripts/ir_follower.py`, lalu jalankan ulang launch.
Karena build memakai `--symlink-install`, perubahan biasanya langsung terpakai. Jika tidak terasa,
jalankan `colcon build --symlink-install` lagi.
 
**D. Mencoba lintasan lain.** Gunakan `world:=lf_world_race3.world` (lintasan Race 3 yang lebih pendek).
 
**E. Memakai lintasan buatan sendiri.** Ganti `line_track_gz.sdf` di root repo, lalu jalankan
`python3 src/worlds/convert_line_track_sdf.py` dan `colcon build --symlink-install`. Skrip konversi
mengharapkan struktur yang sama dengan file bawaan: model `line_track` dengan link `floor` dan
link `line`, yang berisi segmen `box` dan sambungan `cylinder` secara berurutan. Ujung bebas
segmen pertama menjadi titik start dan sambungan terakhir menjadi finish.
 
## Konfigurasi dan tuning
 
Parameter node `ir_follower` diatur di `src/launch/spawn_robot.launch.py`. Nilai default saat ini:
 
| Parameter | Nilai | Keterangan |
|---|---|---|
| `kp` | 3.0 | Gain proporsional |
| `kd` | 0.1 | Gain derivatif (jaga tetap kecil) |
| `speed` | 0.4 | Kecepatan maju maksimum (m/s) |
| `threshold` | 55.0 | Intensitas di bawah nilai ini dianggap garis |
| `max_turn` | 2.0 | Batas kecepatan putar (rad/s) |
| `slow_gain` | 0.3 | Seberapa besar robot melambat di tikungan (0 = tidak melambat) |
| `alpha` | 0.35 | Koefisien low-pass filter untuk error |
| `lost_grace` | 0.25 | Lama `COAST` sebelum mulai mencari garis (s) |
| `search_turn` | 3.0 | Kecepatan putar saat `SEARCH` (rad/s) |
| `search_speed` | 0.02 | Kecepatan maju saat `SEARCH` (m/s) |
| `reacquire_speed` | 0.04 | Kecepatan maju saat `REACQUIRE` (m/s) |
| `reacquire_time` | 0.25 | Lama fase `REACQUIRE` (s) |
| `finish_stop` | `true` | Berhenti otomatis di area finish |
| `finish_x`, `finish_y` | dari metadata world | Pusat kotak finish |
| `finish_half_x`, `finish_half_y` | 0.2 / 0.2 | Setengah ukuran kotak finish (m) |
 
Mengubah parameter saat simulasi berjalan (tanpa restart):
 
```bash
ros2 param set /ir_follower kp 2.5
ros2 param set /ir_follower speed 0.3
```
 
Tips tuning: naikkan `kp` bila robot lambat berbelok, turunkan bila bergoyang (*oscillate*);
turunkan `speed` dan naikkan `slow_gain` bila sering keluar jalur di tikungan tajam.
 
### Mengubah jumlah atau posisi sensor
 
`src/urdf/tambah_ir.py` menyisipkan blok array sensor IR ke `lf_robot.urdf` (dan membuat cadangan
`.bak_kamera`). Konstanta `N` dan `JARAK` di skrip itu harus **sama** dengan `N` dan `JARAK`
di `ir_follower.py`. Skrip menolak berjalan jika sensor IR sudah ada.
 
## Topik ROS
 
| Topik | Tipe | Arah | Keterangan |
|---|---|---|---|
| `/ir/ir_0` … `/ir/ir_6` | `sensor_msgs/LaserScan` | Gazebo → node | `ranges[0]` = jarak, `intensities[0]` = pantulan (garis ≈ 10, lantai ≈ 100) |
| `/cmd_vel` | `geometry_msgs/Twist` | node → Gazebo | Perintah gerak robot |
| `/odom` | `nav_msgs/Odometry` | Gazebo → node | Dipakai untuk deteksi finish |
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` | Model URDF |
 
Contoh memantau sensor tengah:
 
```bash
ros2 topic echo /ir/ir_3 --field intensities
```
 
Mengendalikan robot manual (tanpa `ir_follower`), memakai paket yang sudah ada di image:
 
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
 
## Memakai GPU (opsional)
 
GPU hanya mempercepat **tampilan** jendela Gazebo. Fisika dan sensor tetap dihitung CPU.
Yang tidak punya GPU cukup memakai `./docker/run_humble.sh`.
 
```bash
./docker/run_humble_gpu.sh
```
 
Skrip memilih cara yang sesuai secara otomatis:
 
| Sistem | Cara | Yang dibutuhkan |
|---|---|---|
| Windows + WSL | D3D12 (semua merek GPU) | Driver GPU Windows terbaru, lalu `wsl --update` |
| Linux, GPU Intel atau AMD | `/dev/dri` (driver Mesa) | Tidak ada tambahan |
| Linux, kartu NVIDIA | NVIDIA Container Toolkit | Pasang toolkit, lalu `GPU_MODE=nvidia ./docker/run_humble_gpu.sh` |
 
Cek apakah GPU terpakai (di dalam container):
 
```bash
glxinfo -B | grep "OpenGL renderer"
```
 
`llvmpipe` berarti masih CPU. Nama GPU (misalnya `D3D12 (NVIDIA ...)` atau nama GPU Intel/AMD)
berarti GPU terpakai.
 
Tips:
- Laptop dua GPU di WSL: `GPU_NAMA=NVIDIA ./docker/run_humble_gpu.sh` (ganti NVIDIA dengan AMD atau Intel).
- Cek merek GPU di Linux: `lspci | grep -E "VGA|3D"`.
- Laptop Linux dengan Intel dan NVIDIA: coba mode Intel dulu (`GPU_MODE=dri`), karena paling sederhana.
 
## Alur kerja git tim
 
- Jangan langsung bekerja di `main`. Buat cabang sendiri: `git switch -c nama/fitur`.
- Sebelum mulai, selalu `git pull` dulu.
- Jangan commit `build/`, `install/`, `log/`, atau file hasil generate (lihat daftar di bagian
  [Struktur repositori](#struktur-repositori)).
- Setelah selesai, push cabangmu, buat **Pull Request**, lalu digabung ke `main`.
- Semua file memakai akhir baris Linux (LF) lewat `.gitattributes`, jadi aman diedit dari Windows.
 
## Masalah umum
 
| Masalah | Solusi |
|---|---|
| `permission denied` saat `docker` | Linux biasa: `sudo usermod -aG docker $USER`, lalu keluar dan masuk lagi |
| Jendela Gazebo tidak muncul (Linux biasa) | `sudo apt install x11-xserver-utils`, lalu jalankan `./docker/run_humble.sh` lagi |
| Jendela Gazebo tidak muncul (WSL) | Pastikan WSLg aktif: `wsl --update` di PowerShell, lalu `wsl --shutdown` |
| `Image lf_humble:siap belum ada` | Jalankan `./docker/build_image.sh` |
| Container dengan nama `lf_humble` sudah ada | `docker rm -f lf_humble` |
| `World '...' tidak ditemukan` saat launch | Generator belum dijalankan. Jalankan `./docker/start_simulation.sh` atau `python3 convert_line_track_sdf.py` di `src/worlds`, lalu `colcon build` |
| Robot diam dan terus berputar (`SEARCH`) | Garis tidak terbaca: cek `ros2 topic echo /ir/ir_3 --field intensities` dan nilai `threshold` |
| Robot langsung berhenti saat spawn | Posisi spawn masuk kotak finish, atau data IR belum ada (log: `Data sensor IR timeout`) |
| `Error getting username: no matching password record` | Sudah ditangani `run_humble.sh` (membuat `/etc/passwd` sementara). Pastikan memakai skrip itu |
 
## Pengembangan lanjutan (ide)
 
- Mengisi `description`, `maintainer`, dan `license` di `src/package.xml` (masih `TODO`).
- Menjalankan ulang uji lintasan Race 3 dengan parameter kontrol terbaru.
- Membuat pengujian otomatis (`gui:=false`) yang memeriksa robot mencapai finish.
 
## Tim
 
Proyek kelompok **9**.
 
| No | Nama | NIM |
|---|---|---|
| 1 | Diva Maharani Putri | 25/556014/PA/23332 |
| 2 | Almira Ahadia Agustin | 25/561232/PA/23660 |
| 3 | Kayla Aura Nandra | 25/561405/PA/23668 |
| 4 | Giantitavia Seca Septia | 25/565351/PA/23842 |
| 5 | Noval Ramadhani Putra Indarto | 25/568219/PA/23990 |

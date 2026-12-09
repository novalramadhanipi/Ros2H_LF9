# Line Follower ROS 2 (Gazebo), Proyek Kelompok

Simulasi robot line follower bentuk unicorn dengan 7 sensor IR (plugin bawaan Gazebo
`gazebo_ros_ray_sensor`). Berjalan di dalam Docker (ROS 2 Humble + Gazebo Classic),
jadi semua anggota memakai lingkungan yang sama, apa pun versi Ubuntu-nya.

## Isi repositori

- `src/` : paket ROS (URDF robot, pembuat lintasan, launch file, program kontrol)
- `docker/` : Dockerfile dan skrip untuk menjalankan lingkungan

## Persiapan (sekali saja)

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

Lalu **keluar dari sesi dan masuk lagi** (atau restart), kemudian tes: `docker run --rm hello-world`.
Panduan resmi: https://docs.docker.com/engine/install/ubuntu/

**Windows + WSL (Ubuntu di WSL):**

1. Pasang Docker Desktop di Windows.
2. Docker Desktop, Settings, Resources, WSL Integration: aktifkan untuk distro Ubuntu kamu.
3. Di terminal WSL: `docker run --rm hello-world`.
4. Simpan repositori di dalam WSL (misalnya `~/`), **bukan** di `/mnt/c/...`.

### 2. Ambil kode

```bash
git clone https://github.com/USERNAME/NAMA-REPO.git lf_ws
cd lf_ws
```

### 3. Bangun image (unduhan beberapa GB, hanya sekali)

```bash
./docker/build_image.sh
```

## Menjalankan simulasi

```bash
./docker/run_humble.sh        # membuka container (prompt berubah)
./docker/start_simulation.sh      # di DALAM container: buat lintasan, build, jalankan simulasi
```

Terminal tambahan (untuk memantau topik):

```bash
./docker/enter_container.sh
ros2 topic list
```

Kalau Gazebo terasa berat di laptop tanpa GPU: di
`src/urdf/lf_robot.urdf` ganti `<visualize>true</visualize>`
menjadi `<visualize>false</visualize>` (hanya untuk dirimu, jangan di-commit).

## Lintasan (race 3)

Gambar asli `src/worlds/rute3_route.png` berisi zigzag seperti simbol resistor
dengan tikungan hampir 180°, sehingga tidak bisa diikuti robot 21 cm dengan
barisan sensor IR 14 cm. Karena itu `src/worlds/make_track_image.py` mengubah
bentuk makro sirkuit (mulai di penanda hijau, jalur atas, tikungan kanan, jalur
tengah, tikungan kiri) menjadi satu loop halus yang bisa dilalui:

- lebar garis 3 cm, tinggi 2 mm, radius minimum ±0,17 m
- panjang satu putaran ±15,7 m
- output: `rute3_track.obj`, `lf_world_race3.world`, `track_meta.json`,
  dan `rute3_track_preview.png` (semua hasil generate, tidak di-commit)

Jalankan ulang generator (di dalam container) dengan:

```bash
cd /ws/src/worlds && python3 make_track_image.py
```

`docker/start_simulation.sh` sudah menjalankannya otomatis sebelum build.

## Aturan git bersama

- Jangan langsung di `main`. Buat cabang sendiri dulu `git switch -c nama/fitur`.
- Sebelum mulai prompt ini dulu `git pull`.
- Jangan commit `build/`, `install/`, `log/`, atau `lf_world.world`.
- Kalo selesai push cabangmu, buat Pull Request, lalu digabung ke `main`.

## Masalah umum

| Masalah | Solusi |
|---|---|
| `permission denied` saat `docker` | Linux biasa: `sudo usermod -aG docker $USER`, lalu keluar dan masuk lagi |
| Jendela Gazebo tidak muncul (Linux biasa) | `sudo apt install x11-xserver-utils`, lalu jalankan `./docker/run.sh` lagi |
| Jendela Gazebo tidak muncul (WSL) | Pastikan WSLg aktif: `wsl --update` di PowerShell, lalu `wsl --shutdown` |
| `Image lf_humble:siap belum ada` | Jalankan `./docker/build_image.sh` |
| Container dengan nama `lf_humble` sudah ada | `docker rm -f lf_humble` |

## Memakai GPU (opsional)

GPU hanya mempercepat **tampilan** jendela Gazebo. Fisika dan sensor tetap dihitung CPU.
Yang tidak punya GPU cukup memakai `./docker/run_humble.sh`.

Menjalankan dengan GPU:

```bash
./docker/run_humble_gpu.sh
```

Skrip memilih cara yang sesuai secara otomatis:

| Sistem | Cara | Yang dibutuhkan |
|---|---|---|
| Windows + WSL | D3D12 (semua merek GPU) | driver GPU Windows terbaru, lalu `wsl --update` |
| Linux, GPU Intel atau AMD | `/dev/dri` (driver Mesa) | tidak ada tambahan |
| Linux, kartu NVIDIA | NVIDIA Container Toolkit | pasang toolkit, lalu `GPU_MODE=nvidia ./docker/run_humble_gpu.sh` |

Cek apakah GPU terpakai (di dalam container):

```bash
glxinfo -B | grep "OpenGL renderer"
```

`llvmpipe` berarti masih CPU. Nama GPU (misalnya `D3D12 (NVIDIA ...)` atau nama GPU Intel/AMD) berarti GPU terpakai.

Tips:
- Laptop dua GPU di WSL: `GPU_NAMA=NVIDIA ./docker/run_humble_gpu.sh` (ganti NVIDIA dengan AMD atau Intel).
- Cek merek GPU di Linux: `lspci | grep -E "VGA|3D"`.
- Laptop Linux dengan Intel dan NVIDIA: coba mode Intel dulu (`GPU_MODE=dri`), karena paling sederhana.

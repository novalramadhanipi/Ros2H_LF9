#!/usr/bin/env bash
# Membuka container ROS 2 Humble untuk proyek line follower.
# ini tanpa GPU

set -e

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   
IMAGE="lf_humble:siap"
GPU="${GPU:-0}"                
GPU_MODE="${GPU_MODE:-auto}"   
GPU_NAMA="${GPU_NAMA:-}"       

if ! docker image inspect "$IMAGE" > /dev/null 2>&1; then
  echo "Image $IMAGE belum ada. Jalankan dulu: ./docker/build_image.sh"
  exit 1
fi

OPSI_GUI=()                            
OPSI_GPU=()                            
GRAFIK=(-e LIBGL_ALWAYS_SOFTWARE=1)    

if grep -qi microsoft /proc/version 2>/dev/null && [ -d /mnt/wslg ]; then
  # ===== WSL (WSLg) =====
  echo "[run] Terdeteksi WSL (WSLg)"
  OPSI_GUI=(
    -e DISPLAY="$DISPLAY"
    -e WAYLAND_DISPLAY="$WAYLAND_DISPLAY"
    -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir
    -v /tmp/.X11-unix:/tmp/.X11-unix
    -v /mnt/wslg:/mnt/wslg
  )
  if [ "$GPU" = "1" ]; then
    if [ -e /dev/dxg ] && [ -d /usr/lib/wsl/lib ]; then
      echo "[run] Mode GPU: WSL (D3D12)"
      OPSI_GPU=(--device=/dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro)
      GRAFIK=(-e GALLIUM_DRIVER=d3d12 -e LD_LIBRARY_PATH=/usr/lib/wsl/lib)
      if [ -n "$GPU_NAMA" ]; then
        GRAFIK+=(-e MESA_D3D12_DEFAULT_ADAPTER_NAME="$GPU_NAMA")
      fi
    else
      echo "[run] /dev/dxg atau /usr/lib/wsl/lib tidak ada: GPU tidak tersedia, memakai CPU"
    fi
  fi
else
  # ===== Linux biasa (X11 / XWayland) =====
  echo "[run] Terdeteksi Linux biasa (X11)"
  xhost +SI:localuser:"$(id -un)" > /dev/null 2>&1 \
    || xhost +local: > /dev/null 2>&1 \
    || echo "[run] Peringatan: xhost gagal. Pasang: sudo apt install x11-xserver-utils"
  OPSI_GUI=(
    -e DISPLAY="$DISPLAY"
    -e QT_X11_NO_MITSHM=1
    -v /tmp/.X11-unix:/tmp/.X11-unix
  )
  if [ "$GPU" = "1" ]; then
    MODE="$GPU_MODE"
    if [ "$MODE" = "auto" ]; then
      if [ -d /dev/dri ]; then
        MODE=dri
      elif command -v nvidia-smi > /dev/null 2>&1; then
        MODE=nvidia
      else
        MODE=none
      fi
    fi
    case "$MODE" in
      dri)
        echo "[run] Mode GPU: Linux (/dev/dri, driver Mesa)"
        OPSI_GPU=(--device=/dev/dri)
        for f in /dev/dri/*; do
          if [ -e "$f" ]; then
            OPSI_GPU+=(--group-add "$(stat -c '%g' "$f")")
          fi
        done
        GRAFIK=(-e INTEL_FORCE_PROBE=b090)
        ;;
      nvidia)
        echo "[run] Mode GPU: Linux (NVIDIA Container Toolkit)"
        OPSI_GPU=(--gpus all)
        GRAFIK=(
          -e NVIDIA_VISIBLE_DEVICES=all
          -e NVIDIA_DRIVER_CAPABILITIES=all
          -e __NV_PRIME_RENDER_OFFLOAD=1
          -e __GLX_VENDOR_LIBRARY_NAME=nvidia
        )
        ;;
      *)
        echo "[run] GPU tidak ditemukan, memakai CPU"
        ;;
    esac
  fi
fi

# ===== Perbaiki "Error getting username: no matching password record" =====
# Gazebo (lewat libignition-transport) memanggil getpwuid(getuid()). Saat
# container dijalankan dengan --user UID:GID milik host, UID tersebut belum
# tentu ada di /etc/passwd container, sehingga lookup gagal dan gzclient
# mencetak error di atas. Kita buat /etc/passwd dan /etc/group sementara yang
# berisi akun image + akun host, lalu mount read-only ke container.
RUNTIME_DIR="${TMPDIR:-/tmp}/lf_humble-uid-$(id -u)"
mkdir -p "$RUNTIME_DIR"
PASSWD_FILE="$RUNTIME_DIR/passwd"
GROUP_FILE="$RUNTIME_DIR/group"

# Ambil daftar akun bawaan image supaya user sistem tetap bisa di-resolve.
docker run --rm --entrypoint cat "$IMAGE" /etc/passwd > "$PASSWD_FILE" 2>/dev/null || true
docker run --rm --entrypoint cat "$IMAGE" /etc/group  > "$GROUP_FILE"  2>/dev/null || true

# Tambahkan akun host bila UID/GID-nya belum terdaftar.
if ! awk -F: -v u="$(id -u)" '$3 == u { found = 1 } END { exit !found }' "$PASSWD_FILE"; then
  printf '%s:x:%s:%s:%s:/home/dev:/bin/bash\n' \
    "$(id -un)" "$(id -u)" "$(id -g)" "$(id -un)" >> "$PASSWD_FILE"
fi
if ! awk -F: -v g="$(id -g)" '$3 == g { found = 1 } END { exit !found }' "$GROUP_FILE"; then
  printf '%s:x:%s:\n' "$(id -gn)" "$(id -g)" >> "$GROUP_FILE"
fi

docker run -it --rm --init \
  --name lf_humble \
  --user "$(id -u):$(id -g)" \
  "${OPSI_GUI[@]}" \
  "${OPSI_GPU[@]}" \
  "${GRAFIK[@]}" \
  -v "$PASSWD_FILE":/etc/passwd:ro \
  -v "$GROUP_FILE":/etc/group:ro \
  -v "$REPO":/ws \
  -w /ws \
  "$IMAGE" \
  bash -c 'source /opt/ros/humble/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; exec bash'
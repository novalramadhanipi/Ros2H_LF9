#!/usr/bin/env bash
# Menjalankan container dengan GPU. Pilihan (opsional):
# ini pakai gpu, kode sama dengan run_humble.sh namunn kode ini untuk mengatur agar bisa pakai GPU (1)
export GPU=1
exec "$(dirname "${BASH_SOURCE[0]}")/run_humble.sh" "$@"

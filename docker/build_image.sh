#!/usr/bin/env bash
# Membangun image Docker (Jika Dockerfile diubah jalankan ulang ini)
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
docker build -t lf_humble:siap .
echo "Doneee lanjutt run humble bolookuu"

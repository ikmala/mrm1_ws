#!/bin/bash
# Dorong kedua repo ke salinan bare di Jetson (~/git_backup).  Jalankan setelah commit: bash tools/backup_push.sh
# Catatan: ini salinan di mesin LAIN dari laptop, tetapi masih satu robot; salinan di luar robot (remote privat) tetap disarankan.
set -u
for d in "$HOME/mrm1_ws" "$HOME/MRM1"; do
  (cd "$d" && git push -q jetson HEAD:refs/heads/main && echo "OK  $(basename $d) $(git rev-parse --short HEAD)") || echo "GAGAL $(basename $d)"
done

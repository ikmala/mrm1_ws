# Daftar siap produksi MRM1 (diperbarui 2026-11-23)

## Sudah ada
- 10 layanan Jetson aktif dan hidup saat boot; 0 galat/24 jam; firewall jaringan aktif.
- Pengaman worker misi: lokalisasi map->odom basi (>2 s, toleransi 3 s) membatalkan goal; robot menjauh dari goal (>0,5 m) membatalkan goal;
  pendekatan akhir oleh worker (hadap goal, maju lurus, putar) dengan batas waktu/jarak; peringatan cahaya rendah (<45/255).
- Giliran kamera (mati saat navigasi, hidup saat scan). Analisis semantic memakai venv AI (ultralytics + CUDA).
- Salinan kode di Jetson: `bash tools/backup_push.sh` (bare repo `~/git_backup`). Titik pulih lama: `~/backups/titik_pulih_20261123_1424`.

## Belum / perlu keputusan
1. Kalibrasi motor (kecepatan nyata ~26% maju, ~54% putar). Menggerakkan robot: uji bertahap, e-stop.
2. Penyebab AMCL berhenti memperbarui (sesekali). Probe: `~/probe.py` di Jetson (merekam saat robot bergerak).
3. Jurnal persisten (`Storage=persistent` di journald) -- butuh sudo; sebab reboot 18:12 tidak diketahui.
4. Mulai otomatis aman setelah boot (Nav2, penerima kamera) dengan kanal gerak tetap DISARMED -- butuh unit systemd (sudo).
5. Matikan layanan duplikat (`mrm1-nav-guard`, `mrm1-capture`, gateway lama di ~/mrm1_ws) untuk menurunkan beban -- butuh sudo.
6. Salinan di luar robot (remote git privat / cadangan berkala di luar Jetson).
7. Pengujian berulang di robot: misi yang sama 10x, catat sukses/gagal dan jejak.
8. Belum terbukti di robot: scan penuh, IK/tancap, semantic map, mapping SLAM, statistik dashboard.
9. Keamanan: tanpa token (keputusan operator); batasi dengan firewall; pertimbangkan SSH kunci saja.

## Sebelum tiap misi (manual sampai ada pra-cek otomatis)
Jam sinkron; pose awal cocok di peta; lampu cukup (foto >45/255); kanal basis ARMED; e-stop di tangan; jalur kosong.

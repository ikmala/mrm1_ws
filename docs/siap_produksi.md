# Daftar siap produksi MRM1 (diperbarui 2026-11-27)

Arsitektur: laptop = otak, Jetson = driver/sensor (sejak 2026-11-26).

## Sudah ada
- Layanan Jetson (driver motor/lengan, sensor, telemetri, teleop, arm, gateway edge, timesync dari laptop) hidup saat boot; firewall kampus aktif.
- Pengaman worker misi: lokalisasi map->odom basi (>2 s, toleransi 3 s) membatalkan goal; overshoot >0,5 m membatalkan goal;
  pendekatan akhir oleh worker (mode scan); pemulihan Nav2 otomatis (maks 3x); peringatan cahaya rendah (<45/255).
- Gateway: deteksi TF Nav2 basi, penghentian proses bersih + pembersihan SHM, **pengaman servo kamera** (tilt ditolak bila ESP32 diam).
- **Rosbag otomatis** tiap misi + alat putar ulang; dua algoritma semantic (YOLOv8-seg / MobileSAM) + alat pembanding.
- Cadangan kode: `bash tools/backup_push.sh` (bare repo di Jetson `~/git_backup`).

## Belum / perlu keputusan
1. Pindah ke laptop baru: ikuti `docs/PINDAH_LAPTOP_BARU.md` (IP laptop tertanam di Jetson wajib diganti).
2. Remote di luar robot (GitHub privat) -- belum ada; cadangan hanya di Jetson.
3. Jalankan `sudo bash ~/perbaiki_servo.sh` di Jetson (aturan port ESP32 1-2.4.2) bila belum.
4. Kalibrasi motor (kecepatan nyata ~26% maju, ~54% putar). Uji bertahap, e-stop.
5. Penyebab TF map->odom kontroler sesekali basi dan 3x crash Jetson (dugaan daya) belum terbukti.
6. Jurnal persisten Jetson: `sudo mkdir -p /var/log/journal && sudo systemctl restart systemd-journald`.
7. Pengujian berulang: misi yang sama 10x, catat sukses/gagal (rosbag tiap misi sudah tersedia untuk analisis).
8. Perbandingan YOLOv8-seg vs MobileSAM baru 1 tanaman (GHB-R2-01); perlu banyak sesi.
9. Keamanan: tanpa token (keputusan operator); batasi dengan firewall; pertimbangkan SSH kunci saja.

## Sebelum tiap misi
Jam sinkron; Siapkan sistem -> semua lencana hijau (termasuk Servo kamera); pose awal cocok di peta; lampu cukup;
e-stop di tangan; jalur kosong; disk laptop > 5 GB (rosbag).

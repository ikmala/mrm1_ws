> **ARSIP (2026-11-26):** arsitektur ini DITINGGALKAN; sistem kembali ke laptop = otak. Lihat `~/mrm1_ws/docs/catatan_perubahan_20261123_27.md` dan `~/mrm1_ws/docs/PINDAH_LAPTOP_BARU.md`.

# Arsitektur "semua di Jetson, aplikasi = tampilan" (2026-11-23)

Keputusan operator: skema aplikasi LAMA (semua halaman lama) dipertahankan, tetapi SELURUH layanan berjalan di Jetson; laptop tidak lagi menjadi bagian sistem.  Halaman baru Nav Terjaga dan Misi Stasiun DIHAPUS dari aplikasi (kode backend-nya tetap ada di gateway edge, tanpa UI).

## Komponen di Jetson
| Layanan | Peran | Port |
|---|---|---|
| `mrm1-dashboard` (BARU) | gateway peran-laptop untuk aplikasi: WebSocket telemetri, REST, pipeline (penerima telemetri/RGB-D, visualisasi robot, Nav2 lokal, IK, soil_target, semantic viewer), server teleop/arm | 9091 (aplikasi), 51002 telemetri, 51003 teleop, 51004 arm, 7447 Zenoh, 8081 video |
| `mrm1-web-gateway` | gateway edge (servo, kamera, persiapan, penjaga, endpoint Nav Terjaga/misi tanpa UI) | **9093** (dulu 9091) |
| layanan robot (`mobile-sensors`, `teleop-tcp-client`, `arm-tcp-client`, `telemetry-sender`, `nav-guard`, `capture`) | perangkat keras dan pengaman | |
Ruang kerja dashboard: `~/mrm1_dash` (src dari laptop: mrm1_dashboard, mrm1_semantic_mapping, mrm1_arm, mrm1_mobile, mrm1_description, mrm1_algorithms; `colcon build --symlink-install` di atas `~/mrm1_ws/install`), data di `~/mrm1_dash/{maps,config,missions,captures,hasil}` (`MRM1_WS_DIR`).  Domain ROS 7 + `ROS_LOCALHOST_ONLY=1` (terisolasi dari domain 0 robot; jembatan hanya TCP/Zenoh lewat 127.0.0.1).
Python dashboard: `PYTHONNOUSERSITE=1` + `PYTHONPATH=~/mrm1_dash/pylibs` (tautan ke paket user-site KECUALI numpy/pyzed): NumPy apt 1.21 + OpenCV apt 4.5 cocok, FastAPI/zenoh tetap tersedia; NumPy 2 bersama TIDAK disentuh.
Aplikasi (AppImage): alamat bawaan `ws://100.124.25.87:9091,ws://192.168.198.199:9091` (Tailscale lalu LAN kabel); preset hanya "Jetson langsung" dan "Jetson: Tailscale lalu LAN"; port dibaca dari alamat; gateway mengizinkan loopback, Tailscale, dan `MRM1_ALLOWED_NETS=192.168.198.0/24`.
Klien robot: `telemetry-sender`, `teleop-tcp-client`, `arm-tcp-client` memakai drop-in `80-dashboard-local.conf` (host `127.0.0.1`); penerbit kamera: Zenoh ke `tcp/127.0.0.1:7447`; jam: `systemd-timesyncd` (NTP lewat internet/tethering), `mrm1-timesync` di-MASK (berkasnya di ~mrm1/backups).

Unit lengkap: `deploy/jetson/mrm1-dashboard.service` (salinan dari Jetson).  **Variabel wajib:** `MRM1_RMW_IMPLEMENTATION=rmw_fastrtps_cpp` dan `MRM1_ROS_DOMAIN_ID=7`: `arm_ik_node` dan `soil_target` memaksa CycloneDDS (tidak terpasang di Jetson) kecuali ditimpa; tanpanya "Siapkan sistem" di Misi Terpadu gagal ("Node belum siap": IK arm, Target tanah, Penghentian).

## Terbukti (2026-11-23)
Aplikasi hasil build -> gateway Jetson: 8 halaman lama termuat dan terhubung; Peta & Tanaman penuh (25 tanaman); Kamera "LIVE" dari Jetson (V4L2 -> Zenoh loopback -> penerima -> :8081); Nav2 lokal naik bersih (0 galat TF dan 0 "Message Filter dropping", dulu ~28/menit lewat WiFi); teleop/arm tersambung lokal dan DISARMED; /cmd_vel satu penerbit.
## BELUM terbukti / tersisa
Gerak nyata lewat jalur ini (Nav2 goal, teleop, arm) belum diuji; Misi Terpadu (persiapan IK/soil_target, scan, semantic) belum dijalankan; paket AI (YOLO/SAM di venv `~/venvs/mrm1_ai`) belum dihubungkan ke node semantic; Mapping SLAM belum dicoba; Dashboard statistik berisi data kosong (data lama ada di laptop: `~/mrm1_ws/{captures,hasil}`).
Beban: Nav2 + kamera lama (penerbit 266% CPU karena JPEG 2K + zlib depth ke Zenoh) + penerima menyala bersamaan membuat load ~10 dan 70 C: kamera dan streaming perlu dioptimalkan (laju/resolusi stream) dan dimatikan saat tak dipakai.

## Cara KEMBALI ke pola lama (laptop sebagai gateway)
1. Jetson: hapus drop-in `80-dashboard-local.conf` di `mrm1-telemetry-sender`, `mrm1-teleop-tcp-client`, `mrm1-arm-tcp-client`, dan `80-port.conf` di `mrm1-web-gateway`; `systemctl disable --now mrm1-dashboard`; kembalikan `mrm1-timesync.service` dari `~/backups/mrm1-timesync.service.pre-ntp-20261123` (hapus symlink mask), `systemctl disable --now systemd-timesyncd`; kembalikan default Zenoh kamera (`tcp/192.168.198.190:7447`, `tcp/100.65.166.116:7447`) di dua penerbit; `daemon-reload` dan restart layanan.
2. Laptop: `sudo systemctl enable --now mrm1-dashboard-laptop`; aplikasi: preset alamat laptop, atau pasang `MRM.AppImage.bak-*` terakhir.
3. Titik pulih penuh: `~/backups/titik_pulih_20261123_1424/PULIHKAN.md`.

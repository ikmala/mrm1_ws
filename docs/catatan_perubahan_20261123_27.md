# Catatan perubahan 23-27 November 2026

## Arsitektur
- 23 Nov: percobaan "semua di Jetson" (dashboard di Jetson). **Ditinggalkan 26 Nov**: beban Jetson 13-20
  (depth stereo CPU 200-266%), TF map->odom kontroler Nav2 sesekali basi, Jetson crash 3x tanpa log.
- 26 Nov: kembali ke **laptop = otak**. Skrip pemulihan Jetson: `tools/kembali_ke_laptop.jetson.sh`.
  Aplikasi default `ws://127.0.0.1:9091` (preset "Laptop ini"). Beban Jetson turun ke ~1,5-4.

## Misi (`mrm1_arm/arm_plant_mission.py`)
- Pengaman lokalisasi basi (`loc_stale_s` 2,0 s, toleransi 3 s), pengaman overshoot (0,5 m), pendekatan akhir oleh
  worker (hadap, maju 0,25, putar) hanya untuk mode scan; uji rute tidak diubah.
- Pemulihan Nav2 otomatis (maks 3x), `diag.json` per misi, berhenti bila navigasi gagal 2x berturut-turut.
- Giliran kamera (`camera_duty`) tersedia tetapi **mati bawaan**.
- Peringatan cahaya rendah (kecerahan foto < 45/255).
- Stasiun "seberang" per polybag (scan dari sisi berlawanan).
- **Dua algoritma semantic** (27 Nov), dipilih per misi: `yolo` (mask YOLOv8m-seg) atau `mobilesam`
  (kotak YOLO melon -> MobileSAM, mengikuti `YoloPromptSam` plant-recon-viewpoints; mask daun disaring hijau;
  prompt dibatch 8 untuk GPU 4 GB). Parameter `semantic_segmenter`; tercatat di `semantic_map.json`.
  Target tanah lengan tetap YOLO. Catatan: model "YOLO" = **YOLOv8m-seg**, bukan v8n.

## Gateway (`~/MRM1/backend`)
- Penghentian proses bersih (SIGINT -> SIGTERM -> SIGKILL per grup), pembersihan SHM Fast DDS yatim (tiap 300 s).
- Deteksi "Transform data too old" Nav2 -> goal dibatalkan, kesiapan Nav2 merah.
- **Rosbag otomatis tiap misi** (26 Nov): `hasil/soil_missions/<id>/rosbag/` (zstd, ~4 MB/menit), lidar, odom, TF,
  peta, AMCL, jalur Nav2, costmap, cmd_vel, lengan, kamera kecil 320x180 ~1,5 Hz. Tidak merekam bila disk < 5 GB.
  Matikan: `MRM1_MISSION_ROSBAG=0`.
- **Pengaman servo kamera** (27 Nov): gateway edge menolak tilt bila ESP32 tidak membalas `/camera/servo_status`
  dalam 6 s; laptop membaca `servo_health` edge; lencana "Servo kamera" merah bila diam.

## Aplikasi MRM (frontend)
- Semua halaman dirapikan untuk HKI: warna primer hijau `#2f7d4f`, status bar putih, tanpa teks penjelas tambahan.
- Dihapus: "Buka dari HP", deteksi kematangan melon.
- Misi Terpadu: pilihan **Algoritma semantic: YOLOv8-seg | MobileSAM**.

## Alat baru (`tools/`)
- `putar_ulang_misi.sh <id_misi> [kecepatan]`: putar rosbag misi di RViz (domain ROS 42, terpisah dari robot).
- `bandingkan_semantic.py <id_sesi>`: proses ulang FOTO SESI YANG SAMA dengan kedua algoritma ->
  `semantic_map_yolo/`, `semantic_map_mobilesam/`, `banding_segmentasi.csv`.
- `backup_push.sh`, `run_all_tests.sh`, `kembali_ke_laptop.jetson.sh`.

## Perangkat keras / Jetson
- ESP32 servo kamera kini di port USB **1-2.4.2** (aturan udev lama 1-2.4.3). Skrip `~/perbaiki_servo.sh` di Jetson
  menerima kedua port. Kedua adaptor FTDI berserial kembar -> dikenali dari lubang colokan.
- Sensor NPK tidak dipakai: layanan user `mrm1-soil-sensor` dimatikan (`systemctl --user enable --now mrm1-soil-sensor` untuk menyalakan lagi).
- AP Ruijie kampus harus dikembalikan ke pengelola kampus; profil `TA-Progres*` dihapus dari Jetson.

## Repositori
- Remote git hanya cadangan di Jetson (`~/git_backup/*.git`); **belum ada GitHub**.

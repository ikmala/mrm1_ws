# SOP Misi Semantic Plant Map (opsi A: alamat per ID tanaman)

> **Pembaruan 2026-11-27 (berlaku di atas isi lama):**
> - Arsitektur: laptop = otak; aplikasi MRM -> Misi Terpadu. Robot berjalan sendiri dengan Nav2 (tidak lagi diangkat manual).
> - Sebelum misi: Siapkan sistem; semua lencana hijau, termasuk **Servo kamera** (tilt diuji dari halaman Kamera).
>   ESP32 servo di port USB 1-2.4.2/1-2.4.3; bila lencana merah periksa kabel lalu Siapkan sistem lagi.
> - Pilih **Algoritma semantic** (YOLOv8-seg atau MobileSAM). Untuk perbandingan pakai `tools/bandingkan_semantic.py`.
> - Setiap misi otomatis direkam (rosbag); putar ulang: `bash tools/putar_ulang_misi.sh <id_misi>`.
> - Sensor NPK tidak dipakai (layanan dimatikan). Lampu greenhouse: foto harus > 45/255.
> - E-stop fisik di tangan untuk setiap gerak.

Diuji penuh 2026-10-20 di greenhouse (misi `gh_20261020`, 25 tanaman). Hasil acuan:
`~/mrm1_ws/hasil/2026-10-20/` (README berisi laporan lengkap).

Robot diangkat/ditaruh manual ke depan tiap tanaman. Pose robot TIDAK dipakai; tiap scan
ditaruh di peta lewat ID tanaman (1 polybag = 1 tanaman). Semua pengolahan offline di laptop.

## 0. Persiapan (setiap sesi)
- Jetson + ZED menyala, laptop di WiFi **RB941-Robot**. Laptop bisa pindah sendiri ke TelU-Guest:
  saat misi matikan autoconnect-nya (`nmcli con mod id "TelU-Guest" connection.autoconnect no`,
  juga "TelU-Guest 1", "TelU-Guestikmal"); kembalikan `yes` setelah misi.
- Di SETIAP terminal laptop: `export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
  (pipeline dashboard memakai CycloneDDS; FastDDS bawaan hanya setengah terhubung).
- JANGAN cabut/ganti kabel LAN, tethering, atau WiFi laptop selama misi. Bila terlanjur: stop lalu
  start lagi telemetry_receiver, rgbd_receiver, robot_visualization, mapping di dashboard; bila
  dashboard sendiri "Menunggu /map": `sudo systemctl restart mrm1-dashboard-laptop`.
- Jam Jetson bisa reset ke 1970 (tanpa internet) → stempel data salah. Cek `ssh mrm1@192.168.198.199 date`;
  perbaiki: `ssh -t mrm1@192.168.198.199 "sudo date -s '$(date '+%Y-%m-%d %H:%M:%S')' && sudo hwclock -w"`.
- LiDAR Lakibeam = Ethernet (192.168.198.2). Bila dicolok setelah Jetson boot:
  `sudo systemctl restart mrm1-mobile-sensors mrm1-telemetry-sender` (di Jetson).
- ZED di Jetson dinyalakan manual (log `~/zed2i_zenoh.log`):
  `nohup bash -lc "source /opt/ros/humble/setup.bash && source ~/mrm1_ws/install/setup.bash && exec ros2 run mrm1_perception zed2i_rgbd_publisher --ros-args -p serial_number:=34654505 -p stream_depth_downsample:=2" > ~/zed2i_zenoh.log 2>&1 &`
- Dashboard laptop: nyalakan telemetry_receiver dan rgbd_receiver. Cek: `ros2 topic hz /semantic_transport/rgb` (~1 Hz).

## 1. Peta 2D greenhouse (sekali; ulangi hanya bila tata letak berubah)
1. Dashboard → Mapping → ARM teleop, kecepatan 20–25 %, susuri SEMUA lorong, kembali ke titik awal.
2. "Simpan peta" → `~/mrm1_ws/maps/peta_Greenhouse.yaml` (acuan: 11,5 × 8,1 m, res 5 cm).
3. Disarm teleop, hentikan mapping.

## 2. Alamat tanaman (sekali)
```
python3 ~/mrm1_ws/tools/plant_registry.py ~/mrm1_ws/maps/peta_Greenhouse.yaml   # http://127.0.0.1:8766
```
- Format ID: `GHB-R<baris>-<nn>` → isi kolom Baris `GHB-R1`, `GHB-R2`, ...
- Klik PUSAT polybag, SERET ke arah robot berdiri saat scan (sisi lorong), lepas. Tanaman berikut
  di baris yang sama cukup diklik, urut sesuai posisi fisik.
- Hasil: `~/mrm1_ws/maps/peta_Greenhouse_plants.json`. Tempel label ID di tiap polybag.

## 3. Scan tiap tanaman
Kamera: tilt servo DS3218 = **55°** (sudut lebih kecil = menunduk). Nyalakan servo service di Jetson
(`curl -X POST http://192.168.198.199:9091/api/service/start_camera_servo`; service otomatis ke 90°),
lalu `curl -X POST http://192.168.198.199:9091/api/servo/ds3218 -H 'Content-Type: application/json' -d '{"angle": 55}'`.
Lift lengan diturunkan (tahan "Turun" sampai berhenti di limit switch). JANGAN restart servo service
selama misi (tilt kembali 90°).

Catat kondisi misi di `~/mrm1_ws/captures/<misi>/mission_info.json` (lihat contoh misi gh_20261020).
```
ros2 run mrm1_semantic_mapping plant_scan --ros-args -p mission:=gh_$(date +%Y%m%d) \
    -p count:=3 -p interval_s:=1.0 -p registry:=$HOME/mrm1_ws/maps/peta_Greenhouse_plants.json
```
Untuk tiap tanaman: taruh robot di lorong menghadap tegak lurus polybag, ketik ID, ikuti pemandu
(`MAJU/MUNDUR/GESER`) sampai `PAS (2/2)`; robot jangan disentuh sampai `OK ... 3 frame tersimpan`.
- Target jarak 0,80 ± 0,05 m (kamera → permukaan depan polybag), geser ≤ 10 cm, lantai harus terdeteksi.
- Target = polybag barisan TERDEPAN yang paling tengah. Bila polybag target tertutup daun/lengan,
  pemandu memakai titik tengah 2 tetangga sebaris (`VIRTUAL`) — hanya untuk tanaman di tengah baris.
- Scan pagi–siang (cahaya sore membuat gambar redup).
- Salah/ulang scan: data lama dipindah keluar folder misi (mis. `<misi>_scan_lama/`) sebelum diproses.

## 4. Proses offline → semantic map
```
M=~/mrm1_ws/captures/gh_YYYYMMDD
ros2 run mrm1_semantic_mapping plant_density_offline $M \
    --model ~/grasp_ws/runs/melon_4cls/seg_yolov8m2/weights/best.pt --segment --imgsz 640
ros2 run mrm1_semantic_mapping semantic_plant_map $M --registry ~/mrm1_ws/maps/peta_Greenhouse_plants.json \
    --analysis analysis_seg
bash ~/mrm1_ws/tools/lihat_semantic_map.sh $M        # RViz: peta 2D + point cloud 3D
```
Durasi per sesi bergantung pada jumlah frame; cek progres pada log Misi 4.

Hasil di `$M/semantic_map/`:
- `map_annotated.png` peta 2D + ID + warna tutupan + tabel; `plants.csv` metrik per tanaman (median frame);
- `semantic_map.json` posisi + metrik + graf DBL-GNG (frame map);
- `semantic_map.ply` warna KELAS: daun hijau, buah oranye, polybag ungu, tanah cokelat, dinding abu;
  `semantic_map_rgb.ply` warna asli kamera;
- per frame `<ID>/<waktu>/analysis_seg/overlay.jpg` (box dan mask YOLOv8m-seg, graf DBL-GNG).

Aturan pipeline (sudah di kode):
- Daun/buah dibagi ke polybag terdekat HORIZONTAL di 3-D (bukan kolom gambar); > 0,6 m dari semua
  polybag dibuang (tanaman di luar kaca).
- Bidang lantai RANSAC menegakkan model 3-D; `ground=fallback` di CSV = lantai tak terlihat (tinggi hanya perkiraan).
- Tanah = titik mask polybag > 6 cm di belakang dinding depan & ≤ 12 cm di bawah bibir (geometri, bukan warna).
- Kerimbunan TIDAK lagi jadi fokus (2026-10-20); kolom tutupan/rimbun di plants.csv abaikan. Fokus = data semantic (objek ber-ID di peta).

## 5. Arsip
Salin `$M/semantic_map/`, peta, registry, model, dan tar data misi ke `~/mrm1_ws/hasil/<tanggal>/`
+ README (lihat contoh 2026-10-20) sebelum memproses ulang dengan model baru.

## Lewat dashboard MRM1 Monitor (sejak 2026-10-20)
Misi 3 & 4 bisa dijalankan dari menu **Misi** (tab "Misi 3 · Scan" dan "Misi 4 · Semantic map"):
pilih/buat misi → Set tilt (55°) → Mulai sesi scan → pilih tanaman di peta → Scan → ikuti pemandu
(pratinjau + jarak/geser live) → tanaman berikutnya terpilih otomatis → Akhiri sesi → tab Misi 4 →
Proses → peta beranotasi, tabel objek, overlay per tanaman. Menu **Semantic 3D** menampilkan hasil
3D (warna kelas, bisa dinyalakan/matikan per kelas). Backend: `mrm1_dashboard/plant_mission.py`
(endpoint `/api/plantscan/*`); frontend: `~/melonbot-dashboard/src/views/{MissionView,SemanticMapView}.jsx`.
Setelah mengubah backend: `sudo systemctl restart mrm1-dashboard-laptop`; setelah mengubah frontend:
`cd ~/melonbot-dashboard && npx vite build && npx electron-builder --linux dir --config electron-builder.yml`.

## Scan multi-sudut (servo otomatis, sejak 2026-10-20 malam; BELUM diuji dengan robot)
- Dashboard Misi 3: centang "Scan 3 sudut" (default 45,85,115) — sesi otomatis set tilt pemandu (55°).
  CLI: tambah `-p tilt_sweep:=45,85,115 -p aim_tilt:=55 -p count:=1 -p edge_url:=http://192.168.198.199:9091`.
- Alur per tanaman: pemandu PAS di 55° → servo 45° (bawah: tanah/bukaan polybag, ACUAN) → 85° (tengah) →
  115° (atas, s.d. ±2 m) → kembali 55°. scan.json berisi sweep_id, tilt_deg, view, reference.
- Putar lengan ke samping sebelum scan agar tidak menutupi bukaan polybag di sudut bawah.
- Pipeline: frame tengah/atas memakai polybag + lantai frame bawah yang diputar (rotasi dari lantai bila
  terlihat, kalau tidak dari servo × `--tilt-scale 0.85`), lalu geser ICP dari bagian daun yang tumpang
  tindih; daun/buah dari semua sudut digabung jadi objek unik 3-D (plants.csv: views, leaf_objects, fruit_objects).
- Kalibrasi ulang saat robot menyala: foto lantai di beberapa sudut servo → bandingkan pitch terukur
  (faktor 0,85 dari uji 45°→55°).

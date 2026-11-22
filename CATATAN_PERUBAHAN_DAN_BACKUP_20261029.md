# Catatan perubahan MRM1 dan backup

Dicatat: 2026-10-29T16:18:46.456367+07:00
Workspace: /home/ais/mrm1_ws
Dashboard: /home/ais/melonbot-dashboard
Lokasi backup: /home/ais/backups/mrm1_20261029_161846

## Tujuan akhir misi

Satu kali kunjungan tiap tanaman: siapkan seluruh layanan -> navigasi dan hadap
polybag -> scan tiga sudut -> target tanah dari scan kunjungan itu -> penancapan
sensor -> simpan pembacaan tanah -> angkat sensor dan istirahatkan arm -> lanjut
ke tanaman berikutnya. Setelah semua ID pilihan selesai, proses scan menjadi
semantic map yang digabungkan dengan peta 2D. Data sensor dan hasil map memakai
session_id dan waktu mulai sesi yang sama; waktu asli tiap scan/sampel disimpan.

## Perubahan yang tersimpan

1. Jarak pendekatan semua 25 ID tanaman pada misi sensor/terpadu berubah dari
   0,80 m menjadi 0,70 m (sumbu kamera ke pusat polybag), setara 0,72 m dari
   pusat base_footprint. Registry dan alamat pusat tanaman tidak digeser.
2. Misi terpadu tersedia di dashboard: persiapan, pemilihan tanaman, uji tanpa
   penancapan atau misi lengkap, pemantauan tahap, penghentian, serta hasil.
   Alur sensor dengan semantic map lama dan scan/semantic lama tetap tersedia.
3. Snapshot tiga sudut 45/85/115 derajat disimpan per tanaman. TF pada waktu
   gambar disimpan; frame bawah digunakan kembali untuk target arm sehingga
   tidak menggunakan snapshot dari kunjungan berbeda atau TF setelah inferensi.
4. Target tanah divalidasi menggunakan lantai, dinding/bukaan polybag dan depth.
   Alamat registry memilih wilayah pencarian, bukan koordinat tancap final.
   Pencocokan ID menolak tanah tetangga/ambigu. Source session_scan+local_depth.
5. IK real menggunakan gateway; reposisi basis otomatis menuju jangkauan kerja
   p 0,30..0,38 m, acuan 0,33 m. Homing/feedback lift dan feedback sendi menjadi
   bagian eksekusi. Naik keluar dan pose istirahat harus terkonfirmasi sebelum
   basis berangkat lagi. Target dibersihkan setelah urutan sensor.
6. Pembacaan NPK, moisture, temperature, EC, pH dicatat per session_id/plant_id
   hanya saat probe tertancap (dwell default 5 detik). Sampel invalid/tidak segar
   ditolak. Nol sampel valid berarti gagal pengukuran, tidak dianggap sukses.
7. Hasil disimpan di captures/<session_id>/ dan hasil/soil_missions/<session_id>/.
   Ada scan RGB-D, TF, soil_target.json, soil_measurement.json, CSV nilai sensor,
   CSV status, semantic JSON/PLY/CSV dan peta anotasi. Hasil parsial tetap disimpan.
8. Generate semantic map berjalan setelah seluruh ID selesai. Data sensor dan
   target tanah saat kunjungan ikut dimuat dalam semantic JSON. Mode uji tidak
   menghasilkan nilai sensor. ID yang belum lengkap tidak diklaim selesai.
9. Nav2 harus mengembalikan action sukses dan pose berada dalam toleransi.
   Sukses dengan pose tidak sesuai selama 2 detik dilaporkan sebagai kegagalan,
   bukan menunggu timeout 180 detik atau melanjutkan scan. Status goal memiliki
   generation agar tujuan yang diganti/dibatalkan tidak dianggap masih berlaku.
10. Driver basis/arm systemd tidak boleh diluncurkan lagi hanya karena gateway
    edge menyebut idle atau TCP terputus. Persiapan membaca systemctl is-active
    melalui SSH BatchMode read-only; status tidak pasti menolak peluncuran baru
    jika tidak ada bukti stack terhubung. Ini memperbaiki konflik serial dan
    dua sumber odometri yang sebelumnya bergantian terpaut sekitar satu meter.
11. Proses scan/semantic lama dan misi sensor/terpadu berbagi kunci penjadwalan.
    Penghentian membatalkan producer, Nav2, soil dan IK lalu menonaktifkan kontrol.
12. Penanganan logger INFO/ERROR Humble diperbaiki agar kegagalan layanan tidak
    menyebabkan ValueError perubahan severity. Validasi soil geometry, sumber
    semantic, pemilihan map, kesiapan cancel dan pembatasan path turut disimpan.

## File penting

- mrm1_ws/src/mrm1_arm/mrm1_arm/arm_plant_mission.py
- mrm1_ws/src/mrm1_arm/mrm1_arm/soil_target.py
- mrm1_ws/src/mrm1_arm/mrm1_arm/session_measurements.py
- mrm1_ws/src/mrm1_arm/mrm1_arm/arm_ik_node.py
- mrm1_ws/src/mrm1_dashboard/mrm1_dashboard/soil_mission.py
- mrm1_ws/src/mrm1_dashboard/mrm1_dashboard/plant_mission.py
- mrm1_ws/src/mrm1_dashboard/mrm1_dashboard/web_gateway.py
- mrm1_ws/src/mrm1_dashboard/mrm1_dashboard/soil_measurements.py
- mrm1_ws/src/mrm1_semantic_mapping/mrm1_semantic_mapping/soil_map_target.py
- mrm1_ws/src/mrm1_semantic_mapping/mrm1_semantic_mapping/soil_geometry.py
- mrm1_ws/src/mrm1_semantic_mapping/mrm1_semantic_mapping/semantic_plant_map.py
- mrm1_ws/src/mrm1_semantic_mapping/mrm1_semantic_mapping/plant_density_offline.py
- mrm1_ws/src/mrm1_mobile/launch/remote_nav2.launch.py
- melonbot-dashboard/src/views/SoilMissionView.jsx dan komponen/sidebar/App/CSS
- melonbot-dashboard/release/linux-unpacked/resources/app.asar (desktop terpasang)

## Dokumentasi rinci di mrm1_ws/docs

- misi_terpadu_scan_sensor.md
- misi_sensor_dashboard.md
- semantic_map_soil_targets.md
- sensor_media_tanam.md
- nav2_final_alignment_20261029.md
- soil_target_scan_fix_20261029.md
- validasi_tanah_polybag.md
- perhitungan_kinematik_lengan.md

## Validasi dan temuan lapangan

Build Vite/desktop berhasil. Pengujian gabungan sebelumnya 27 lolos; setelah
perbaikan startup tambahan, pengujian manager terbaru 12 lolos. Pengujian meliputi
urutan dua tanaman, gagal scan/insert menghentikan alur, dry-run, frame/TF yang
dipakai ulang, pencocokan target, sampel dwell, identitas sesi dan hasil semantic.
Hasil ini tidak berarti seluruh misi fisik telah selesai tanpa masalah.

Konflik driver tambahan sudah dibersihkan; driver utama Jetson tetap dikelola
mrm1-mobile-sensors.service dan mrm1-arm-driver.service. Setelah satu driver basis,
odometri diam stabil pada 118 sampel selama 6 detik. Lokalisasi dipulihkan dari
pose awal, odometri konsisten dan pencocokan LiDAR lokal, lalu diam stabil lagi.

Pada sesi 20261029_160236_689851, GHB-R1-01 berhasil navigasi dan scan (640 titik
tanah), reposisi basis selesai, lalu lift timeout: 0,180 -> 0,207 m tanpa feedback.
Graph Jetson menunjukkan nol subscriber /arm/joint_command dan nol publisher
/joint_states serta /lift/steps. Misi dibatalkan, kontrol dinonaktifkan dan koneksi
agent arm utama dimulai ulang; pada pemeriksaan saat itu OpenRB belum reconnect.
Pengguna diminta RESET OpenRB. Jangan menganggap perintah reset tersebut sudah
diverifikasi hanya dari catatan lama.

Status TERBARU saat backup (dibaca kembali dari dashboard, mengungguli catatan
kejadian lama):
- running: False
- run_id: 20261029_161157_072190
- progress: {"phase": "failed", "plant_id": "GHB-R1-02", "message": "Pengukuran gagal: Tidak ada pembacaan sensor valid saat sensor tertancap.", "time": 1793265285.4676297}

Pada sesi terbaru 20261029_161157_072190 untuk GHB-R1-02, navigasi dan scan berhasil
(1203 titik tanah), tetapi hasil insert dilaporkan gagal karena tidak ada sampel
sensor valid saat tertancap. Belum ada CSV nilai sensor atau semantic map untuk
sesi tersebut. Alur penerimaan data sensor/dwell masih perlu diperiksa; jangan
mengklaim misi lengkap sudah berhasil atau masalah sensor sudah teratasi.

## Cakupan dan pemulihan backup

Dua ZIP berisi seluruh folder yang diminta, termasuk source, build/install/log,
config, maps, captures, hasil, backup lama, node_modules dan desktop release yang
memang ada di dalam kedua folder. Symlink dipertahankan sebagai symlink.
Tidak ada pengecualian file di dalam folder. Ini salinan filesystem saat layanan
masih hidup; log aktif dapat bertambah setelah diarsipkan. Saat pencatatan tidak
ada misi yang berjalan.

Arsip:
- /home/ais/backups/mrm1_20261029_161846/mrm1_ws.zip
- /home/ais/backups/mrm1_20261029_161846/melonbot-dashboard.zip

Selesai pembuatan, script memeriksa CRC seluruh entri ZIP dan menulis SHA256SUMS
serta backup_manifest.json. Hasil pemeriksaan aktual ada pada manifest tersebut.

Untuk pemulihan, ekstrak di direktori staging dahulu agar tidak menimpa pekerjaan
baru. Kedua ZIP mempunyai direktori akar mrm1_ws/ dan melonbot-dashboard/.
Symlink build/install banyak menunjuk /home/ais, jadi pemulihan paling sesuai pada
path asli. Jika dipindah ke mesin/path lain, bangun ulang workspace dengan colcon
serta dependency ROS2 Humble/CycloneDDS dan dashboard dengan npm.

Backup ini mencakup dua folder LAPTOP, bukan seluruh filesystem Jetson atau
konfigurasi /etc/systemd di luar folder. Model eksternal ~/grasp_ws dan ~/models,
firmware yang sudah ter-flash, ROS /opt/ros/humble, serta ~/.ros/log berada di luar
cakupan folder yang diminta. Service laptop memakai ROS_DOMAIN_ID=7,
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp dan
CYCLONEDDS_URI=file:///home/ais/mrm1_ws/config/cyclonedds_laptop.xml.

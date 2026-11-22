# Misi terpadu: scan dan sensor tanah dalam sekali jalan

Menu Misi Sensor Tanah memiliki alur **Terpadu** dan **Sensor saja**.
Jarak pendekatan tetap 0,70 m dari sumbu kamera ke pusat polybag.

## Pengoperasian

1. Pilih peta dan pastikan posisi awal melalui Nav2.
2. **Siapkan seluruh sistem** menjalankan layanan basis/arm Jetson bila belum
   aktif, kamera, servo, penerima RGB-D/telemetri, TF, IK, target tanah, Nav2
   serta kontrol basis/arm. Persiapan tidak mengirim tujuan gerak.
3. Pilih tanaman dan alur Terpadu. Mode awal **Uji navigasi + scan** menggerakkan
   basis/kamera dan menghasilkan semantic map tanpa penancapan/data sensor.
   **Penancapan sensor** menjalankan seluruh alur berikut.
4. Per tanaman: tunggu action Nav2 sukses dan pose sesuai, scan RGB-D pada
   45°, 85°, 115°, simpan TF pada timestamp gambar, lalu kamera kembali 45°.
5. Frame bawah dipakai kembali untuk target arm. Alamat registry menentukan
   wilayah pencarian; tinggi nominal 14,5 cm hanya membatasi pencarian.
   Frame ini dianalisis sinkron dengan YOLOv8m-seg (tanpa SAM) sebelum arm
   bergerak. Bukti lantai, dinding polybag dan depth bukaan tetap wajib;
   koordinat akhir berasal dari pengamatan saat itu. Tidak membutuhkan semantic map lama.
   Target harus cocok dengan ID tujuan (maksimal 30 cm, margin tetangga 8 cm).
6. Arm masuk dan menancapkan sensor. Hanya pembacaan valid yang diterima
   selama dwell (default 5 detik) dicatat. Timestamp sumber, bila ada, harus
   segar dan berada dalam jendela dwell. Tanpa timestamp sumber, waktu yang
   dicatat adalah penerimaan laptop. Nilai sebelum penancapan tidak dipakai.
   Nol sampel valid berarti pengukuran gagal, lalu sensor tetap diangkat.
7. Tunggu sensor naik dan feedback sendi pose istirahat terkonfirmasi,
   kemudian basis mundur dan melanjutkan ke tanaman berikutnya.
8. Setelah seluruh ID pilihan selesai, plant_density_offline memproses semua
   scan dengan YOLOv8m-seg (--segment, keluaran analysis_seg), lalu
   semantic_plant_map menggabungkan hasil dengan peta 2D/registry.
   Seluruh ID dan data sensor wajib ada sebelum status selesai.

## Penyimpanan

Satu `session_id` = `YYYYmmdd_HHMMSS_microseconds` dipakai seluruh hasil:

- `captures/<session_id>/mission_info.json`: waktu mulai bersama, daftar ID,
  mode, jarak, tahap terakhir dan waktu selesai.
- `captures/<session_id>/<plant_id>/<frame>/`: RGB-D, scan.json,
  robot_transforms.json, analisis; frame bawah juga berisi soil_target.json.
- `captures/<session_id>/<plant_id>/soil_measurement.json`: sampel saat probe
  tertancap, dengan ID tanaman, sesi dan frame sumber.
- `captures/<session_id>/soil_measurements.csv`: moisture, temperature, EC,
  pH, N, P, K beserta ID tanaman/sesi dan waktu setiap sampel.
- `captures/<session_id>/semantic_map/`: JSON, PLY, CSV tanaman, peta anotasi.
  JSON memuat session_id, session_started_at, generated_at dan data sensor
  per tanaman. Satu sesi tidak berarti seluruh polybag diukur pada detik sama;
  waktu asli setiap scan dan pembacaan tetap disimpan.
- `hasil/soil_missions/<session_id>/`: konfigurasi, status dan results.csv
  tahapan, terpisah dari CSV nilai sensor.

Dashboard menyediakan unduh CSV status, CSV sensor, semantic JSON, point cloud
dan peta. Mode uji tidak menghasilkan pembacaan sensor. Data parsial tetap
tersimpan saat gagal/dibatalkan; robot tidak melanjutkan ke tanaman berikutnya
atau mengklaim misi lengkap. Penghentian membatalkan producer, Nav2, soil dan
IK lalu menonaktifkan kontrol. Jika probe masih tertancap, periksa posisi
sebelum menggerakkan basis. Misi lama dan terpadu berbagi kunci penjadwalan
agar tidak memakai kamera/GPU bersamaan.

## Validasi dan pemasangan

Pengujian tanpa gerak mencakup urutan dua tanaman sebelum generate, kegagalan
scan/insert, dry-run, frame tersimpan dan TF-nya, tanah tetangga/ambigu,
sampel dwell, identitas sesi, persiapan tanpa tujuan gerak, dan regresi
geometri/logger/manager. Gerak fisik alur terpadu belum diuji.

Perubahan backend memerlukan restart mrm1-dashboard-laptop.service. Node
soil yang lama perlu dimuat ulang agar parameter baru tersedia; setelah
restart, manager menyalakannya lewat Siapkan seluruh sistem. UI menolak
memulai alur terpadu bila gateway belum mendukung versi ini.

Backup sebelum perubahan: `backup_20261029_integrated_mission/`.

## Temuan lapangan 15:38–15:48

Persiapan semula menganggap mode idle gateway Jetson berarti driver belum
aktif. Padahal driver basis dan arm sudah berjalan lewat systemd. Peluncuran
tambahan mulai 15:36:13 menimbulkan konflik serial Mega dan dua micro_ros_agent
pada OpenRB. Persiapan kini memakai kembali stack yang kanal TCP-nya sudah
terhubung. Peluncuran tambahan dihentikan lewat gateway edge, sementara
mrm1-mobile-sensors dan mrm1-arm-driver tetap aktif. Kontrol basis/arm
dinonaktifkan selama pemeriksaan. Belum ada uji gerak setelah perbaikan.

Nav2 pada 15:38:35 juga melaporkan sukses setelah error TF map-odom terlalu
lama, meskipun robot masih sekitar 1 m dari tujuan. Guard pose menolak scan;
kini ketidaksesuaian yang menetap 2 detik dilaporkan langsung, tanpa menunggu
180 detik. Pemeriksaan ini tidak memperbaiki penyebab latensi TF itu sendiri.

Perbaikan lanjutan 15:56: guard TCP saja tidak cukup saat koneksi basis belum
pulih setelah restart. Dua driver basis kembali teramati dengan odometri
bergantian terpaut sekitar 1 m saat robot diam. Persiapan kini memeriksa
status mrm1-mobile-sensors dan mrm1-arm-driver lewat systemctl is-active
melalui SSH BatchMode read-only. Status aktif/activating tidak diluncurkan
ulang walaupun TCP disconnected. Status tak diketahui tanpa kanal tersambung
menolak peluncuran tambahan. Dua belas pengujian manager lolos, termasuk
kasus koneksi terputus dan driver systemd aktif. Driver tambahan dihentikan,
odometri satu driver stabil pada 118 sampel selama 6 detik. Lokalisasi
dipulihkan dari pose awal yang pernah dipasang, odometri konsisten dan
pencocokan scan lokal (median galat LiDAR terhadap peta sebelum fit 2,5 cm).
Persiapan lengkap setelah restart berhasil dengan satu driver per hardware.

# Scan tanah arm: target kosong dan logger gagal — 29 Oktober 2026

Kasus `arm_soil/20261029_104102_254`: YOLO mendeteksi polybag dan terdapat
140 titik tanah valid pada P3, tetapi `target_plant=None`. Penyebab:
snapshot biasa tidak memiliki scan.json dan analisis hanya memilih target
untuk scan tanaman. `soil_target` lalu salah melaporkan tidak ada polybag.

Perbaikan:

- Opsi `plant_density_offline --select-target` memilih target untuk snapshot
  biasa; default analisis umum tidak berubah. Kriteria tetap polybag utuh,
  barisan terdepan, paling dekat tengah citra. Tidak memilih tetangga hanya
  karena tetangga mempunyai tanah yang lebih mudah dideteksi.
- `soil_target` memakai opsi tersebut, memeriksa validasi tanah dan berkas
  cloud, serta membatalkan target lama ketika scan baru dimulai.
- Logger pembungkus pada `arm_plant_mission.log` dan `soil_target._status`
  memakai baris pemanggilan terpisah untuk INFO dan ERROR. Humble mengikat
  severity dengan lokasi pemanggilan; callable dinamis di satu baris
  menimbulkan `Logger severity cannot be changed between calls`.
- Scan baru 10:45 memilih polybag dengan benar, tetapi kandidat tanah pada
  kain ditolak validasi. Pass resolusi 1280 untuk SEMUA kelas menurunkan
  deteksi polybag, sehingga tidak dipakai sebagai pengganti pass 640.
- Opsi tambahan `--soil-imgsz 1280` hanya menambah kandidat kelas tanah;
  deteksi polybag tetap 640. `soil_target.soil_imgsz=1280` default. Kandidat
  tetap melalui SAM, depth dan validasi geometris dalam bukaan polybag.

Verifikasi:

- Foto gagal asli: target P3, 140 titik valid setelah pemilihan diperbaiki.
- Foto 10:45 dengan dua skala: target P1, 165 titik valid.
- Service `/arm/scan_soil` dengan snapshot BARU `20261029_104931_574`:
  success=True, 158 titik valid, target mast_link (0.786,-0.020,0.032) m;
  p=0.736 m. Ini koordinat observasi saat uji, bukan target untuk digunakan
  ulang setelah robot/kamera berpindah. Jarak masih memerlukan reposisi
  sebelum eksekusi arm; pengujian ini TIDAK menjalankan insert_soil.
- Uji regresi log INFO–ERROR–INFO–ERROR lolos; empat uji geometri tanah lolos.

Runtime node soil_target dimuat ulang melalui service pengguna
`mrm1-soil-target-session.service` (transient, bukan autostart). Jangan jalankan
node soil_target kedua bersamaan. Restart bila perlu:
`systemctl --user restart mrm1-soil-target-session.service`.
Untuk kembali ke terminal manual: hentikan service tersebut terlebih dahulu.

Backup kode dan hasil analisis awal: `backup_20261029_soil_target/`.
Tidak ada perubahan sudut kamera atau penancapan sensor pada pengujian ini.

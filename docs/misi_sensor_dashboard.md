# Misi Sensor Tanah dari dashboard

Menu **Misi Sensor Tanah** terpisah dari **Misi Scan/Semantic**. Scan semantic
membuat peta 3D pada sesi awal; misi sensor dapat dilakukan di waktu lain,
menggunakan alamat tanaman pada registry peta. Koordinat presisi tanah tetap
diambil dari kamera saat robot tiba, bukan mengandalkan koordinat lama untuk
penancapan.

## Penggunaan

Jarak pendekatan misi sensor untuk semua ID adalah **0,70 m dari sumbu kamera
ke pusat polybag** (sebelumnya 0,80 m), atau **0,72 m dari pusat base_footprint**.
Titik tujuan dihitung ulang dari alamat dan arah tiap tanaman setiap misi dimulai;
registry tanaman dan peta semantic tidak perlu digeser. Berlaku untuk mode uji
dan penancapan, dari dashboard maupun terminal. Parameter ROS `view_distance`
dapat mengganti nilai ini secara eksplisit. Jarak ini bukan jarak ke tepi polybag.
Pengaturan jarak misi Scan/Semantic terpisah. Perubahan berlaku pada misi baru;
jarak baru belum diuji dengan gerak robot.

1. Buka **Misi Sensor Tanah**, lalu **Siapkan sistem**. Kamera, penerima RGB-D,
   servo, IK, dan soil_target dijalankan tanpa terminal. Node yang sudah aktif
   dipakai kembali. Persiapan tidak menjalankan misi navigasi/penancapan.
2. Klik **Buka Nav2 & posisi awal**. Pilih peta yang sama dengan registry dan
   pastikan pose robot sesuai keadaan fisik. Jalankan Nav2 lewat menu tersebut.
3. Kembali ke **Misi Sensor Tanah**, aktifkan kontrol basis & arm, dan pilih
   tanaman. Urutan eksekusi mengikuti urutan pilihan.
4. Pilih **Uji navigasi + scan** atau **Penancapan sensor**, lalu tekan tombol
   mulai yang sesuai. Mode awal adalah uji, dan basis tetap bergerak pada mode uji.
5. Pantau tahapan dan log. Misi berhenti bila navigasi, tilt, scan atau penancapan
   gagal. Scan/pemrosesan semantic yang memakai GPU/kamera harus selesai lebih dulu.
6. **Hentikan misi** menghentikan pengatur misi, membatalkan tujuan Nav2, meminta
   pembatalan urutan soil_target dan IK, menghentikan lift/reposisi serta menahan
   target sendi pada feedback terakhir, kemudian menonaktifkan kontrol basis/arm.
   Tidak ada perintah pulang otomatis saat dibatalkan. Jika sensor sedang di tanah,
   periksa posisi dan keluarkan dengan prosedur aman sebelum gerak basis selanjutnya.

## Hasil

- Riwayat dan CSV misi: `~/mrm1_ws/hasil/soil_missions/<id>/`.
- `mission.json`: waktu, mode, registry, dan daftar ID.
- `status.json`: tahap terbaru, ID, pesan, dan waktu.
- `results.csv`: hasil navigasi, scan, penancapan per ID.
- Panel pengukuran menampilkan NPK, kelembapan, suhu, EC dan pH. CSV panel sensor
  berisi pembacaan kontinu beserta waktu; CSV ini terpisah dari CSV status misi,
  sehingga tidak mengklaim tiap pembacaan otomatis milik ID tanaman tertentu.
- Snapshot kamera tetap di `captures/arm_soil`; hasil scan semantic tidak ditimpa.

## Implementasi dan verifikasi

API terpisah `/api/soil-mission/{state,prepare,start,stop}` dan
`/api/soil-mission/csv/<id>`. Kontrol mulai memeriksa node, layanan penghentian,
peta yang cocok, input kamera, Nav2, dan ARM operator. Layanan cancel diperiksa
dengan `service_is_ready()`, bukan sekadar nama layanan pada graph (client
sendiri juga muncul pada graph).

Delapan pengujian lolos untuk validasi ID/mode/peta, ARM operator, deteksi
node lama tanpa cancel, folder terpisah/dry_run, konflik GPU semantic,
persiapan kamera sudah aktif, urutan penghentian, dan regresi logger.
Build desktop berhasil. Integrasi aktual: persiapan kamera/RGB-D/servo/IK/soil
berhasil; API menolak mulai ketika Nav2/basis belum aktif; menu diperiksa pada
Electron. Tidak ada penancapan baru selama pemasangan dashboard.

Backup: `backup_20261029_soil_dashboard/`.

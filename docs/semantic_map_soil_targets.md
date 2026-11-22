# Target sensor dari semantic 3D map — 29 Oktober 2026

## Alur dashboard

1. Misi Scan/Semantic membuat peta dan layer tanah tervalidasi per ID.
2. Pada Misi Sensor Tanah pilih **Sumber target tanah (semantic 3D map)**,
   misalnya `gh_20261028`. Map sumber harus cocok dengan peta Nav2/registry.
3. Pilih ID dan jalankan uji navigasi + konfirmasi depth. Sesudah hasil sesuai,
   mode penancapan menggunakan target yang sudah dikonfirmasi lokal tersebut.

Semantic map kini menyimpan `plants[].soil_target` dengan koordinat `xyz_map`,
jumlah titik, frame map dan versi validasi. Nilai dihitung hanya dari layer
tanah yang sudah lolos validasi, dengan transform yang sama seperti peta 3D.
Peta gh_20261028 telah diperkaya: 24/25 tanaman punya target; yang tanahnya
tidak terlihat tidak dibuatkan koordinat tebakan. Point cloud/foto lama tidak berubah.
Generator peta berikutnya mengekspor metadata target otomatis.

Pengatur misi meneruskan path semantic map dan ID saat ini ke soil_target
melalui SetParameters sebelum scan. ID/alamat registry yang berubah, peta
berbeda, target kosong atau validasi lama ditolak sebelum misi dimulai.

## Konfirmasi lokal

Koordinat semantic map diproyeksikan ke frame kamera pada **timestamp gambar**.
Pemeriksaan mencocokkan polybag yang diamati dengan posisi target peta.
Titik depth diperiksa terhadap tinggi tanah yang tersimpan, bukaan, sidewall
polybag dan bidang lantai. Kandidat daun/buah saat ini dikeluarkan.

Klasifikasi tanah YOLO saat ini bukan syarat penerimaan. Jika segmentasi
polybag tidak cocok/terlewat, sidewall pada depth harus mendukung bentuk bag
(radius terukur 15,25 cm, rim sekitar 25,5 cm): jumlah dan rasio inlier,
luas sudut sidewall, rentang tinggi, batas koreksi, dan pemeriksaan ambiguitas.
Dimensi tersebut spesifik polybag greenhouse saat ini, bukan nilai universal.
Jika bukti tidak cukup, misi berhenti; tidak ada fallback penancapan buta
berdasarkan koordinat peta saja.

Koreksi horizontal maksimum 30 cm, vertikal 12 cm terhadap target semantic.
Ini batas penolakan asosiasi, bukan klaim ketelitian peta 30 cm atau toleransi
penancapan. Peta diberi alamat manual dan AMCL mempunyai galat, sehingga
penentuan titik akhir tetap menggunakan depth lokal. Data kamera yang tidak
tersinkron TF/tidak mempunyai lantai atau objek ambigu ditolak.

## Bukti uji

- 17 pengujian lolos (validasi sumber/ID/data kosong, geometri tanah, pencocokan
  sidewall tanpa YOLO, lantai hilang, validasi dashboard, dan regresi logger).
- Frame gagal `20261029_114524_369`: 1.184 titik terkonfirmasi dengan prior
  semantic dan sidewall depth (replay menggunakan transform saat pemeriksaan).
- Uji layanan baru pada `20261029_120451_024`: success=True, ID GHB-R1-01,
  source `semantic_map+local_depth`, 1.850 titik. Prior map
  (-0.303398, -0.605925, 0.168992) m; koreksi map dari pengamatan lokal
  (-0.232319, -0.089178, 0.007203) m. Koreksi ini menunjukkan perlunya
  pencocokan lokal; peta tidak dianggap presisi untuk penancapan langsung.
- Target hasil konfirmasi dalam mast_link: (0.692, 0.010, 0.086) m;
  p=0.642 m. Angka ini hasil observasi saat uji dan tidak untuk dipakai ulang
  setelah robot/kamera/tanaman berpindah.
- Tidak ada tujuan navigasi baru, waypoint IK atau penancapan pada pengujian
  integrasi ini. Nav2 dimuat kembali untuk TF/lokalisasi dengan pose tersimpan.

Bukti lengkap: `captures/arm_soil/20261029_120451_024/soil_target.json`.
Backup: `backup_20261029_semantic_target/`.

CLI lama tanpa parameter semantic masih dapat dipakai untuk diagnosis kamera.
Alur dashboard Misi Sensor mensyaratkan sumber semantic yang sesuai.

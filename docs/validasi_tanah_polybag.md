# Validasi tanah dalam polybag — 28 Oktober 2026

Tanah pada semantic map berarti media tanam dalam polybag, bukan lantai,
kain polybag, daun, atau permukaan latar yang terdeteksi sebagai kelas tanah.

YOLO/SAM hanya mengusulkan kandidat. `soil_geometry.soil_inside_bag` memeriksa:

- Bukti sidewall polybag yang diamati langsung; jangkar virtual dari sudut lain ditolak.
- Bidang lantai dan arah kamera yang memungkinkan melihat bukaan dari atas.
- Rim polybag pada tinggi 0,08–0,50 m serta ukuran sidewall yang masuk akal.
- Titik berada dalam elips bagian dalam footprint polybag, dekat dan di bawah rim.
- Permukaan mempunyai dukungan sedikitnya 12 titik, ketebalan lokal maksimal ±2,5 cm.
- Kedalaman tidak valid, titik lantai, tetangga, dan objek tinggi ditolak.

Angka tersebut merupakan batas penolakan untuk polybag greenhouse saat ini,
bukan kalibrasi universal. Media yang tertutup atau geometri tidak memadai
menghasilkan kelas tanah kosong. Tidak ada lagi fallback yang mengubah kain
polybag menjadi tanah. Daun/buah yang tersegmentasi dikeluarkan dari kandidat
mask tanah saat analisis baru.

Setiap baris metrik menyimpan `soil_validation` dengan versi, alasan keputusan,
jumlah kandidat dan titik diterima, serta tinggi rim dan permukaan jika tersedia.
Pembangun peta menolak layer tanah lama tanpa validasi. Tanah tidak digeser
mengikuti registrasi daun antar sudut kamera.

## Hasil misi gh_20261028

75 frame dianalisis ulang dari point cloud tersimpan tanpa menjalankan ulang
YOLO/SAM atau mengubah foto/depth mentah. Overlay dibuat ulang dari titik 3D
tervalidasi dan graf DBL-GNG yang tersimpan. Semantic map telah dibangun ulang.

- Tanah dalam peta: 22.705 → 4.851 titik.
- Tinggi tanah baru: 0,1249–0,2544 m dari lantai.
- 24/25 tanaman memiliki tanah tervalidasi; lainnya kosong.
- Titik daun (60.010), buah (6.643), dan polybag (27.277) identik dengan hasil lama.
- Hasil lama: `captures/gh_20261028_before_soil_20261028_160634`.
- Kode lama: `backup_20261028_soil`.

`tools/revalidate_soil.py <mission>` memberi laporan tanpa mengubah berkas.
Tambahkan `--apply` untuk membuat backup dan menerapkan penyaringan ke hasil
lama; sesudahnya jalankan `semantic_plant_map` untuk membangun peta kembali.
Analisis baru melalui `plant_density_offline` memakai aturan ini otomatis.

Verifikasi: empat uji geometri sintetis (medium valid, lantai/objek tinggi/
tetangga, kain/arah kamera, bukti hilang/depth tidak valid), pemeriksaan 75
frame nyata, dan perbandingan point cloud non-tanah sebelum/sesudah.

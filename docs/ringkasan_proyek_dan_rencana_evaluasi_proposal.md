# Ringkasan proyek MRM1 dan rencana evaluasi untuk proposal

Disusun 30 Oktober 2026 berdasarkan source dan berkas hasil yang tersedia. Ini ringkasan bukti pengembangan dan rancangan pengujian, bukan pernyataan seluruh misi sudah berhasil. Tidak ada robot digerakkan untuk menyusun dokumen ini.

## 1. Fokus penelitian dan jawaban untuk dosen

Robot merupakan mobile manipulator untuk mendatangi polybag, memindai tanaman menggunakan kamera RGB-D, menentukan koordinat permukaan tanah, memposisikan sensor tanah menggunakan inverse kinematics (IK), merekam pengukuran, dan menyusun peta semantik.

Jawaban yang dapat disampaikan:

> Saya akan mengevaluasi kemampuan robot menempatkan ujung sensor pada koordinat target tanah. Input pengujian berupa koordinat x, y, z yang ditentukan manual dan koordinat yang dihasilkan sistem persepsi RGB-D. Data yang disajikan meliputi koordinat target, hasil perhitungan IK, posisi ujung sensor setelah gerak, galat posisi, waktu mencapai target, kebutuhan reposisi basis, serta keberhasilan penancapan dan perekaman sensor. Pengujian manual digunakan untuk menilai kemampuan lengan, sedangkan pengujian berbasis kamera digunakan untuk menilai seluruh rantai persepsi hingga eksekusi. Penyebab kegagalan dipisahkan antara target tidak terjangkau, kesalahan persepsi, navigasi, aktuator, komunikasi, dan pembacaan sensor.

## 2. Ukuran dan konfigurasi robot saat ini

| Komponen/parameter | Nilai pada konfigurasi terbaru | Catatan |
|---|---|---|
| Basis bergerak | Track kiri–kanan, dua sisi penggerak | Gerak maju, mundur, dan rotasi |
| Panjang × lebar × tinggi basis pada URDF | 31 × 25 × 9,5 cm | Komentar pengukuran lama menyebut panjang 31,5 cm; ukur ulang fisik sebelum tabel spesifikasi final |
| Pangkal mast_link | Sekitar 9 cm di atas tanah | Acuan z untuk target IK; bukan tinggi bahu |
| Posisi tiang terhadap pusat basis | 2 cm ke depan | Offset mast_x |
| Puncak tiang | Sekitar 60 cm dari tanah | Model mast_h 51 cm di atas pangkal |
| Ketinggian kamera | Sekitar 80 cm dari tanah | Konfigurasi ekstrinsik 69+2 cm di atas mast_link |
| Bahu–siku, l1 | 17,5 cm | Dipendekkan dari 20 cm pada 28 Oktober 2026 |
| Siku–pergelangan, l2 | 25 cm | Parameter model fisik |
| Pergelangan–ujung kerja, d4 | 10 cm | Pastikan titik ini sama dengan titik ujung sensor saat kalibrasi |
| Offset sumbu pan dari tiang | 5 cm ke depan | Dikoreksi sebelum IK dan ditambahkan kembali pada FK |
| Tinggi bahu terhadap mast_link | 18–41 cm | Sekitar 27–50 cm dari tanah |
| Travel lift dalam model | 23 cm | Komentar kode menyebut firmware sekitar 22,7 cm; perlu konfirmasi ukur |
| Gerak posisi lengan | Lift + pan + shoulder + elbow + wrist | Lima variabel sendi; orientasi ujung diberi kendala |
| Rentang pan | Sekitar −28,1° sampai +30,4° | Target lateral besar memerlukan rotasi basis |
| Shoulder pada konvensi joint URDF | −1,79 sampai −0,0524 rad | Sekitar −102,6° sampai −3°; jangan tertukar dengan konvensi simpangan |
| Elbow pada konvensi joint URDF | −0,08 sampai 3,30 rad | Sekitar −4,6° sampai 189,1° |
| Wrist pada konvensi joint URDF | −1,87 sampai 1,87 rad | Sekitar ±107,1° |

Panjang lurus geometris dari tiang: 5+17,5+25+10 = 57,5 cm. Ini panjang rantai dalam keadaan lurus, bukan jaminan semua target pada radius tersebut dapat dieksekusi karena ada batas sendi, tinggi, dan torsi.

Dokumen perhitungan lama masih memuat parameter proposal l1=25,5 cm, l2=30 cm, serta parameter fisik lama l1=20 cm. Jangan menggunakan tabel lama itu sebagai ukuran robot terbaru. Rujukan terbaru adalah arm_kinematics.py, arm_links.urdf.xacro, dan arm_ik_real.launch.py.

## 3. Perangkat dan arsitektur

- ROS2 Humble untuk komunikasi dan node robot; Nav2 untuk navigasi di peta 2D.
- LiDAR untuk pemetaan/lokalisasi/navigasi; kamera ZED2i RGB-D dengan servo pengatur tilt.
- YOLO dan SAM untuk analisis objek/segmentasi; depth dan transformasi TF untuk koordinat 3D.
- Jetson sebagai komputer robot, laptop untuk gateway, pemrosesan dan dashboard Electron.
- Arduino Mega untuk basis; OpenRB-150/micro-ROS dan servo Dynamixel untuk lengan.
- Sensor JXBS-3001-TR-RS melalui Modbus/RS485: kelembapan, suhu, EC, pH, nitrogen, fosfor, kalium. Nilai sensor belum sama dengan validasi akurasi terhadap alat standar.
- Dashboard menyiapkan layanan, menjalankan/menghentikan misi, menampilkan status dan mengekspor data.

## 4. Input, pemrosesan IK, dan keluaran

Input manual adalah PointStamped berisi x,y,z dalam meter dan frame_id, misalnya mast_link. Sumbu x ke depan, y ke kiri, z ke atas mengikuti kerangka robot. Koordinat peta harus ditransformasikan ke kerangka lengan pada waktu yang sesuai; nilai z peta tidak boleh langsung dianggap z terhadap mast_link.

Untuk parameter sekarang:

p = sqrt((x − 0,05)^2 + y^2)

p adalah jarak mendatar dari sumbu pan, bukan jarak pusat basis ke polybag. Batas geometris radial yang digunakan model adalah 0,175–0,525 m, dengan jarak bahu–wrist 0,075–0,425 m. Batas tersebut masih harus melewati pemeriksaan geometri vertikal dan batas setiap sendi.

Jendela kerja operasional pada launch: p=0,30–0,38 m dengan acuan reposisi 0,33 m. Batas ini lebih sempit untuk kebutuhan konfigurasi dan beban shoulder. Keberadaannya bukan bukti kapasitas gaya penancapan telah terukur.

IK menghasilkan lift dan empat sudut; hasil dikonversi ke konvensi URDF/firmware. FK menghitung ulang koordinat ujung untuk memeriksa konsistensi. Target di luar jendela kerja dapat memicu rotasi/translasi basis dan dihitung ulang setelah reposisi.

Ujung lengan boleh berada di bawah bahu: komponen vertikal relatif s=z_target−z_shoulder dapat negatif. Lift tidak wajib membuat bahu sejajar dengan target; solusi tetap harus memenuhi batas sendi dan geometri. Konfigurasi ujung model mempertahankan pitch mendatar. Orientasi fisik probe terhadap ujung kerja harus dicatat tersendiri agar tidak menyamakan gripper mendatar dengan probe vertikal.

## 5. Alur misi terpadu yang dituju

1. Siapkan basis, lengan, Nav2, kamera, servo, telemetry dan node IK/soil_target.
2. Navigasi ke depan polybag dan menghadap target. Jarak pendekatan nominal 0,70 m dari sumbu mast ke pusat polybag, sekitar 0,72 m dari pusat basis; ini bukan jarak tepi robot ke dinding polybag.
3. Ambil tiga tampilan pada setpoint servo 45°,85°,115° beserta RGB, depth, timestamp dan TF. Angka servo bukan langsung sudut optik kamera terhadap lantai; ada kalibrasi ekstrinsik.
4. Tentukan tanah bagian dalam polybag dari scan yang sama. Identitas/posisi polybag pada registry/peta membatasi pencarian; depth lokal mengonfirmasi permukaan saat kunjungan.
5. Reposisi bila perlu, gerakkan lengan ke atas bibir polybag, turun bertahap dan tancapkan probe. Konfigurasi saat ini menggunakan penetrasi nominal 2 cm dan dwell 5 detik; kedalaman nyata harus diukur.
6. Simpan hanya sampel valid saat probe tertancap, kemudian tarik keluar, kembali ke posisi aman dan lanjut tanaman berikutnya.
7. Setelah kunjungan selesai, proses scan menjadi peta semantik yang terhubung dengan data sensor melalui session_id, plant_id dan waktu sesi. Waktu pengambilan masing-masing data tetap dipertahankan, bukan dipaksa identik.

## 6. Bukti keberhasilan dan keterbatasan

Hasil berikut dibaca dari CSV historis yang tersedia saat penyusunan, bukan pengujian baru.

| Bukti | Hasil yang tersedia | Arti dan batas klaim |
|---|---|---|
| arm_fk_model.csv | 52 baris, seluruhnya lolos; galat maksimum sekitar 1,39×10^-13 mm | Konsistensi numerik IK–FK untuk solusi tercatat; bukan akurasi fisik dan tidak mencakup semua input yang ditolak |
| arm_fk_gazebo_actual.csv | 3 baris, seluruhnya lolos; galat 1,61–2,38 mm | Hasil simulasi historis pada konfigurasi saat itu, bukan robot terbaru |
| arm_fk_actual.csv | 40 baris; 1 berlabel lolos; galat posisi 2,40–385,11 mm, median 20,36 mm | FK dari feedback sendi; data campuran perubahan perangkat, kegagalan dan potensi transisi target. Tidak layak langsung dianggap tingkat keberhasilan versi final |
| Navigasi percobaan terdahulu | Log tiba dengan selisih sekitar 3 cm dan 3° | Estimasi dari sistem lokalisasi, belum verifikasi ukur posisi eksternal |
| Misi terpadu GHB-R1-01 | Navigasi, tiga scan, 640 titik tanah dan reposisi berhasil pada sesi 160236 | Eksekusi berikutnya mengalami lift timeout; bukan misi lengkap berhasil |
| Misi terpadu GHB-R1-02 | Navigasi dan scan, 1203 titik tanah pada sesi 161157 | Berakhir gagal karena tidak ada pembacaan sensor valid saat tertancap |
| Peta semantik | Tersedia hasil PLY, JSON, CSV dan overlay sesi 20 Oktober | Membuktikan keluaran pemetaan tersedia; akurasi geometrinya belum dihitung di dokumen ini |
| Pengukuran sensor | CSV umum memiliki 2325 baris | Jumlah catatan, bukan 2325 pengukuran valid di dalam polybag; perlu filter ok, waktu dan konteks |

Contoh baris terbaru FK dari feedback untuk target rendah:

- Target mast_link (0,384610; −0,008031; 0,065629) m.
- Posisi FK dari feedback (0,380532; −0,008119; 0,058816) m.
- Galat posisi sekitar 7,94 mm, pitch sekitar −1,80°, berlabel gagal terhadap kriteria kode.
- Ini estimasi posisi berbasis model dan pembacaan sendi, bukan koordinat ujung yang diukur alat eksternal. Baris lain perlu diaudit kesesuaian target dan fase geraknya sebelum dipakai sebagai hasil final.

Ambang verifier saat ini: posisi <5 mm serta pitch aktual <1°. Ambang ini adalah kriteria desain dalam kode, belum bukti robot fisik konsisten memenuhinya. Label lolos dapat gagal akibat posisi atau orientasi; pisahkan keduanya saat analisis.

## 7. Jenis kegagalan dan penanganan

| Jenis | Kejadian/penyebab yang ditemukan | Makna evaluasi |
|---|---|---|
| Geometris | Target terlalu dekat/jauh atau melampaui batas sendi/pan | Penolakan terencana atau kebutuhan reposisi, bukan selalu kesalahan rumus |
| Jendela kerja | Target masih dalam geometri namun di luar 0,30–0,38 m | Reposisi operasional agar konfigurasi lebih sesuai |
| Aktuator/beban | Shoulder sulit menahan konfigurasi terentang; pernah overload | Lengan atas dipendekkan, beban gripper dikurangi dan jendela kerja dibatasi; kapasitas gaya perlu diuji |
| Lift/komunikasi | Target lift 0,207 m tetapi feedback bertahan 0,180 m; OpenRB tidak terhubung | Solusi numerik ada tetapi eksekusi gagal |
| Izin kendali | HTTP 403 karena basis belum diaktifkan | Reposisi tidak terlaksana; bukan kegagalan mencari solusi IK |
| Persepsi | Tanah terdeteksi di luar polybag atau polybag utuh tidak ditemukan | Diperbaiki dengan validasi interior, depth, TF dan identitas target; tetap perlu uji akurasi terukur |
| Navigasi | Berputar lama/deadzone; driver ganda mengacaukan odometri | Perbaikan pengaturan rotasi, pemeriksaan pose akhir dan pencegahan driver ganda |
| Perekaman hasil | Misi tampak selesai meskipun arm belum berhasil | Alur diperketat agar kegagalan tahap menghentikan proses dan hasil dilaporkan sesuai status |
| Sensor | Tidak ada sampel valid selama probe tertancap pada sesi terakhir | Belum terselesaikan pada catatan terakhir; jangan klaim misi terpadu lengkap berhasil |

Keberhasilan numerik IK, tercapainya pose lengan, keberhasilan tancap, pembacaan sensor dan keberhasilan seluruh misi harus dihitung terpisah.

## 8. Data yang perlu disajikan pada proposal dan laporan

### A. Pengujian lengan dengan target manual

Tujuan: mengetahui pengaruh variasi posisi input terhadap ketepatan ujung sensor, dengan basis diam dan pengaruh kamera dikeluarkan.

Usulan rancangan: 9 titik terjangkau (dekat/tengah/jauh dalam jendela kerja, kiri/tengah/kanan, dengan variasi tinggi termasuk di bawah bahu), masing-masing 5 pengulangan. Jumlah dan kombinasi final disesuaikan ruang aman. Titik dipilih setelah IK serta pemeriksaan tabrakan, tidak langsung menganggap seluruh kombinasi aman. Tambahkan beberapa kasus target di luar ruang kerja untuk menguji penolakan yang benar.

Catat per percobaan:

| ID | Versi konfigurasi | x,y,z target | Lift & sudut perintah | Lift & sudut feedback | x,y,z FK feedback | x,y,z ukur eksternal | Galat posisi | Galat pitch | Waktu gerak | Status/alasan |
|---|---|---|---|---|---|---|---|---|---|---|
| Diisi saat pengujian | l1, tool, kalibrasi | meter | m, derajat | m, derajat | meter | meter | mm | derajat | detik | berhasil/gagal |

Ukur posisi eksternal dengan jig/grid tiga dimensi atau metode ukur lain dengan ketelitian yang dicatat. Jika hanya menggunakan meteran berskala kasar, jangan mengklaim pembuktian akurasi submilimeter. Gunakan titik ujung fisik yang sama dan kerangka koordinat yang sama untuk target dan hasil.

### B. Pengujian persepsi target

Bandingkan koordinat tanah dari RGB-D dengan koordinat acuan ukur pada polybag. Catat ID polybag, jarak, tilt servo, jumlah titik valid, koordinat hasil/acuan, galat, deteksi benar/salah/tidak terdeteksi. Uji oklusi daun, tanah di luar polybag dan polybag tetangga. Target dinilai benar jika berada pada daerah tanah aman di dalam polybag, bukan hanya objek berlabel tanah.

### C. Pengujian reposisi basis

Bandingkan pose awal, target, rotasi/translasi yang diminta dan terukur, p sebelum/sesudah, waktu reposisi, galat pose akhir, serta keberhasilan IK setelah reposisi. Bedakan jarak pendekatan navigasi 0,70 m dari jarak kerja pan 0,30–0,38 m.

### D. Pengujian misi terpadu

Catat per tanaman: nav berhasil, scan valid, target benar, IK tersedia, arm mencapai target, probe masuk ke tanah, kedalaman aktual, sampel sensor valid, tarik kembali aman, hasil tersimpan, dan waktu setiap tahap. Sajikan jumlah keberhasilan dan jumlah percobaan pada setiap tahap dan pada misi penuh. Dry-run dipisahkan dari eksekusi nyata.

Nilai NPK, kelembapan, suhu, EC dan pH dilaporkan dengan satuan dan timestamp. Akurasi nilai sensor memerlukan pembanding yang sesuai; keberhasilan menerima angka melalui Modbus tidak membuktikan akurasi agronomis.

## 9. Rumus evaluasi

- Galat sumbu: ex=x_aktual−x_target, ey=y_aktual−y_target, ez=z_aktual−z_target.
- Galat posisi 3D: e=sqrt(ex²+ey²+ez²). Kalikan 1000 untuk mm bila koordinat dalam meter.
- Rata-rata galat: jumlah e dibagi N.
- RMSE posisi: sqrt(jumlah e² dibagi N).
- Sajikan median, maksimum dan simpangan baku bila ada pengulangan.
- Repeatability: penyebaran hasil berulang pada target yang sama; laporkan simpangan baku tiap sumbu atau jarak RMS terhadap rata-rata posisi. Ini berbeda dari akurasi terhadap target.
- Keberhasilan: n_berhasil/N_percobaan ×100%, dengan definisi dan penyebut jelas.
- Keberhasilan IK numerik: solusi valid dihasilkan pada target yang diharapkan terjangkau. Penolakan target mustahil dilaporkan sebagai keberhasilan validasi batas jika memang seharusnya ditolak.
- Keberhasilan posisi: ujung mencapai toleransi posisi dan orientasi yang ditetapkan sebelum pengujian.
- Keberhasilan misi penuh: seluruh tahap yang diwajibkan berhasil, termasuk data sensor valid dan penyimpanan hasil.

Untuk kriteria posisi, nilai 5 mm dapat ditulis sebagai target desain yang hendak diuji. Jangan menaikkan ambang sesudah melihat hasil hanya untuk meningkatkan persentase. Toleransi aplikasi perlu dijustifikasi dari area tanah aman, dimensi probe dan jarak ke dinding/batang.

Pisahkan tiga galat: deteksi target terhadap acuan, eksekusi arm terhadap target perintah, dan hasil akhir terhadap target fisik. Jangan menyamakan atau menjumlahkan besarnya secara langsung tanpa memperhatikan arah dan kerangka koordinat.

## 10. Grafik dan keluaran yang disarankan

1. Scatter posisi target dan ujung aktual pada bidang XY dan XZ.
2. Grafik galat posisi terhadap jarak p dan tinggi target.
3. Sebaran galat per titik dari pengulangan, bukan hanya satu nilai terbaik.
4. Diagram jumlah lolos/gagal tiap tahap serta kategori penyebab kegagalan.
5. Grafik waktu navigasi, scan, reposisi, tancap, sampling dan pemrosesan akhir.
6. Overlay citra tanah terpilih serta posisi target pada peta sebagai bukti hubungan input persepsi dengan titik tujuan.

## 11. Paragraf siap adaptasi untuk proposal

Penelitian ini mengembangkan robot mobile manipulator untuk pemantauan tanaman dan pengukuran media tanam pada polybag. Sistem memanfaatkan navigasi berbasis peta dua dimensi, akuisisi RGB-D, identifikasi objek dan permukaan tanah, serta inverse kinematics untuk mengarahkan ujung sensor menuju koordinat target. Evaluasi dilakukan bertahap melalui pengujian target koordinat manual, pengujian koordinat hasil persepsi, dan pengujian misi terpadu. Parameter evaluasi mencakup galat posisi ujung sensor, galat orientasi, keterulangan, waktu eksekusi, keberhasilan reposisi, keberhasilan penancapan, dan ketersediaan pembacaan sensor valid. Posisi yang diperkirakan dari feedback sendi dianalisis terpisah dari posisi hasil pengukuran eksternal. Dengan demikian, pengujian dapat mengidentifikasi kontribusi kesalahan persepsi, lokalisasi, model kinematik, aktuator dan komunikasi terhadap keberhasilan penempatan sensor.

## 12. Sumber lokal

- src/mrm1_description/urdf/mrm1.urdf.xacro
- src/mrm1_description/urdf/arm/arm_links.urdf.xacro
- src/mrm1_description/config/camera_extrinsic.yaml
- src/mrm1_algorithms/mrm1_algorithms/arm_kinematics.py
- src/mrm1_arm/launch/arm_ik_real.launch.py
- src/mrm1_arm/mrm1_arm/arm_fk_verifier.py
- hasil/arm_fk_model.csv, hasil/arm_fk_actual.csv, hasil/arm_fk_gazebo_actual.csv
- hasil/misi_tancap_20261029_1051.csv
- hasil/nav2_validation_20261029/mrm1-nav-final-result.json
- hasil/soil_measurements.csv
- hasil/2026-10-20/semantic_map/
- CATATAN_PERUBAHAN_DAN_BACKUP_20261029.md
- docs/misi_terpadu_scan_sensor.md

Dokumen ini dibuat setelah backup tanggal 29 Oktober; ZIP backup yang sudah selesai tidak diubah dan tidak otomatis memuat dokumen baru ini.

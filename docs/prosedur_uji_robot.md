# Prosedur uji robot: rantai Nav terjaga (nomor 6)

> **Pembaruan 2026-11-27 (berlaku di atas isi lama):**
> - Arsitektur: laptop = otak; aplikasi MRM -> Misi Terpadu. Robot berjalan sendiri dengan Nav2 (tidak lagi diangkat manual).
> - Sebelum misi: Siapkan sistem; semua lencana hijau, termasuk **Servo kamera** (tilt diuji dari halaman Kamera).
>   ESP32 servo di port USB 1-2.4.2/1-2.4.3; bila lencana merah periksa kabel lalu Siapkan sistem lagi.
> - Pilih **Algoritma semantic** (YOLOv8-seg atau MobileSAM). Untuk perbandingan pakai `tools/bandingkan_semantic.py`.
> - Setiap misi otomatis direkam (rosbag); putar ulang: `bash tools/putar_ulang_misi.sh <id_misi>`.
> - Sensor NPK tidak dipakai (layanan dimatikan). Lampu greenhouse: foto harus > 45/255.
> - E-stop fisik di tangan untuk setiap gerak.

Status 2026-11-22: **belum dijalankan**; menunggu orang di robot.  Semua uji di bawah menggerakkan motor.  Jangan jalankan tanpa syarat umum.

## Syarat umum (semua wajib, sebelum uji apa pun)
1. Ada orang di dekat robot dengan **tombol stop fisik di tangan**, area di sekitar robot kosong.
2. `python3 tools/robot_preflight.py` (laptop) menghasilkan **HASIL: GO**.
3. Uji bangku (tahap B): **roda/track terangkat bebas**.  Tahap T3 (lantai) hanya setelah tahap B lulus semua dan Anda mengonfirmasi.
4. Kecepatan: bangku 0,10 m/s (dikunci di `robot_bench.py`); batas penjaga 0,25 m/s.  Hentikan SEGERA (tombol stop fisik, lalu `STOP` di aplikasi) bila ada gerak tak terduga.

## Tahap B: uji bangku (roda diangkat), di Jetson
```
# 1. ganti penjaga layanan dengan instans uji (require_amcl=false; di bangku tidak ada lokalisasi bermakna)
sudo systemctl stop mrm1-nav-guard
cd ~/mrm1_ws_auto && source ros_auto.sh && source install/setup.bash
nohup ros2 run mrm1_mobile nav_cmd_guard --ros-args -p require_amcl:=false > ~/guard_bench.log 2>&1 &
# 2. kering dulu (tidak pernah ARM)
python3 robot_bench.py --dry-run
# 3. uji: A nominal+STOP, B detak hilang, C Nav2 berhenti, D penerbit liar
python3 robot_bench.py --run A,B,C,D --confirm-wheels-lifted
# 4. PULIHKAN penjaga layanan (wajib, juga bila uji dibatalkan)
pkill -INT -f "nav_cmd_guard --ros-args -p require_amcl:=false"; sudo systemctl start mrm1-nav-guard
python3 ~/mrm1_ws/tools/robot_preflight.py   # dari laptop: harus GO lagi
```
Kriteria lulus (angka dari simulasi dan uji bangku sebelumnya): A STOP -> `/cmd_vel` nol <= 0,5 s; B TRIPPED ~5 s dengan skala 0,5 setelah 2 s; C HOLD < 2 s;
D TRIPPED <= 4 s (alasan "penerbit /cmd_vel = 2").  Setiap skenario berakhir dengan roda berhenti penuh.

### Uji yang butuh tindakan orang di robot/aplikasi (tahap B, penjaga uji berjalan)
| Uji | Tindakan | Hasil yang benar |
|---|---|---|
| Kendali manual mengambil alih | saat ACTIVE (`--run A` ditahan), ARM teleop basis di aplikasi lalu gerakkan | penjaga DISARMED < 1 s, perintah manual yang berlaku |
| Lidar mati sungguhan | saat ACTIVE, cabut kabel/daya lidar | TRIPPED "/scan basi" <= 1 s, roda berhenti |
| Jaringan putus sungguhan | aplikasi mengirim detak lewat jaringan; putuskan: `tailscale down` di laptop | skala 0,5 setelah 2 s, TRIPPED ~5 s, roda berhenti; jarak henti <= 0,9 m pada 0,25 m/s |
| Tombol stop fisik | saat roda berputar, tekan tombol | roda berhenti; catat apakah daya motor terputus (bukan hanya perintah nol); lepas dan pastikan robot tidak bergerak sendiri |
| Pembatalan saat bergerak | saat ACTIVE dengan goal aktif (butuh T3), `STOP`/`DISARM` | goal dibatalkan (ack di `/auto/cancel_ack`), robot berhenti, tidak melanjutkan setelah ARM ulang |

## Tahap T3: lantai, goal pendek 0,5 m (setelah tahap B lulus dan Anda mengonfirmasi)
1. Robot di titik awal dengan pose diketahui; di aplikasi: pose awal -> usulan lidar -> konfirmasi -> **start sesi dengan "izinkan gerak otonom"** (`motion=true`).
2. Verifikasi harus **siap** (lidar cocok peta); bila tidak, JANGAN ARM; periksa pose.  ARM hanya bila siap.
3. Kirim satu goal 0,5 m di depan robot (di dalam geofence).  Satu orang memegang tombol stop fisik.
4. Ulangi dengan pemutusan jaringan sengaja (`tailscale down`) di tengah gerak: robot berhenti dalam jarak yang dihitung.
5. Naikkan jarak bertahap (0,5 -> 1 -> 2 m) hanya setelah tiap langkah lulus.

## Hentikan segera dan kembalikan ke keadaan aman
`STOP` di aplikasi; `curl -X POST http://100.124.25.87:9091/api/nav/stop`; di Jetson `sudo systemctl restart mrm1-nav-guard` (kembali DISARMED).
Pulihkan penjaga layanan bila instans uji masih berjalan (langkah 4 di atas).


## Uji di lantai (mode `--floor`, hasil 2026-11-23)
`python3 robot_bench.py --floor --run A,C,E --confirm-floor-clear` (hanya A, C, E; B dan D hanya dengan roda diangkat).  Syarat: ruang kosong >= 2 m, orang di robot, tombol stop fisik terjangkau.
Pengaman alat: lurus 0,10 m/s dan STOP otomatis bila odometri > 0,5 m; putar 0,30 rad/s, ABORT bila putaran > 105 derajat, batas 20 s per arah.
Hasil: A STOP -> nol 0,30 s; C HOLD 0,54 s; E putar +90 -> 88,0 derajat, kembali -> 2,0 derajat dari awal, geser posisi 0,07 m (odometri roda, bukan kebenaran dasar).
Catatan: tetap kirim perintah NOL (bukan diam) di jeda antar gerakan, kalau tidak penjaga HOLD "perintah Nav2 basi".
Mematikan penjaga uji: pakai PID dari proses penjaga sendiri (`setsid nohup <biner> & GP=$!`; `kill -INT $GP`), BUKAN `pkill -f` atau `pgrep -f` (pola cocok dengan shell sendiri).

### Uji lurus 2026-11-23 (skenario F)
Perintah 0,10 m/s, odometri 0,803 m (batas waktu 30 s), jarak sebenarnya (meteran) **0,803 m** (operator mengoreksi angka awal 85 cm) -> odometri roda COCOK dengan kenyataan pada uji ini (satu sampel; ulangi sebelum dianggap kalibrasi).  Gerak mulus.  Rata-rata 0,027 m/s jauh di bawah perintah 0,10 m/s dan belum dijelaskan (dugaan deadband motor di lantai); F kini merekam telemetri per detik untuk menjelaskannya.

### Uji bangku penuh di GREENHOUSE, roda diangkat (2026-11-23 12:2x), kecepatan 0,10 m/s, penjaga uji require_amcl=false
A STOP -> /cmd_vel nol 0,30 s | B detak hilang -> TRIPPED 4,55 s (nol 4,59 s; kriteria ~5 s dengan skala 0,5 setelah 2 s) | C HOLD 0,56 s | D penerbit liar -> TRIPPED 1,16 s ("penerbit /cmd_vel = 2 (harus 1)"): 4/4 lulus.
Jaringan di greenhouse: kedua adaptor WiFi Jetson otomatis ke TelU-Guest, internet normal, Tailscale langsung (~4 ms).  Preflight kadang NO-GO sesaat (penemuan DDS lambat via ssh; ulangi).

### Jaringan greenhouse: TelU-Guest buruk, tethering USB HP baik (2026-11-23)
Pengukuran: Jetson -> internet lewat WiFi kampus (2.4 GHz, 20 AP berebut kanal 1/6/11; 5 GHz lemah 17-40%): rata-rata 979 ms, maks 2,6 s, loss 3-37%, putus total >90 s; laptop -> Jetson sempat 100% hilang.
Lewat tethering USB HP (Telkomsel, antarmuka usb2, 10.60.60.201): Jetson -> internet 0% loss, 47-86 ms; laptop -> Jetson (Tailscale relay "sin") 0% loss dari 60 ping, rata-rata 78 ms, maks 181 ms; endpoint aplikasi 0,14-0,28 s.
Konfigurasi: profil NM "Wired connection 2" `ipv4.route-metric 50` (permanen) -> HP jadi rute utama; WiFi kampus (metrik 100/600) tetap cadangan.  Kembali ke WiFi saja: `nmcli con mod "Wired connection 2" ipv4.route-metric -1` lalu `nmcli con up "Wired connection 2"`.
Catatan: firewall MRM1-CAMPUS hanya menutup `wl+`, TIDAK mencakup usb2 (jaringan operator di belakang NAT; risiko rendah, belum ditutup).  Kuota: telemetri ~1-1,6 Mbit/s (~450-700 MB/jam).  kernel Jetson tidak punya fq_codel/cake/tbf (bufferbloat tidak bisa diatasi lewat qdisc).

### Uji pose awal pada DATA NYATA, greenhouse, roda diangkat, tanpa gerak (2026-11-23 ~14:00)
Pose acuan = pose awal sesi Nav2 terakhir (0,0885; -0,4103; yaw -1,309); (0,0) ternyata 0,04 m dari dinding sehingga BUKAN titik awal.  `tools/refine_matrix_real.py`.
Usulan lidar (acuan): (0,0785; -0,5003; yaw -73,5 derajat) = 9 cm dan 1,5 derajat dari tebakan; skor 0,92, inlier 0,97, ambiguitas 0,22-0,54, verdict ok.
Tebakan awal digeser (+0,3 m; -0,3 m & +20 derajat; +0,4 m & -0,3 m & -25 derajat): SEMUA konvergen ke jawaban sama (selisih <= 1 cm, 0,0 derajat), skor 0,91-0,92.
Tebakan yaw SALAH (180 dan +90 derajat): ditolak/cocok-buruk (skor 0,42-0,44, inlier 0,39-0,45, ambiguitas 0,95-0,98) -> pemisahan jelas dari yang benar (0,91) pada gerbang 0,85.
Dua kasus salah-posisi (di dalam dinding / di luar peta) ditolak oleh pra-validasi, BUKAN oleh gerbang skor (belum menguji gerbang di posisi salah-tapi-bebas).
Batas: SATU lokasi; konsistensi != akurasi (belum ada ukuran meteran sebagai kebenaran dasar); lingkungan statis saat uji.

### Misi Terpadu GHB-R2-01, robot di lantai, 2026-11-23 13:53: Nav2 "succeeded" PALSU, robot tidak bergerak
Gejala: halaman Misi: "Nav2 mengaku selesai tetapi pose belum sesuai (selisih 128 cm), scan dibatalkan"; odometri Jetson tetap (0,0), /cmd_vel = 0.  Pemeriksaan pose pascanavigasi MENCEGAH scan di tempat yang salah (pengaman bekerja).
Log Nav2 laptop: "Begin navigating ... to (-0.09,-1.66)" -> dalam 30 ms "tf_help: Transform data too old when converting from map to odom" -> "Reached the goal!" -> "Goal succeeded".
Penyebab (terukur): jam Jetson TERTINGGAL +0,596 s dari laptop.  `mrm1-timesync.py` hanya menanyai 192.168.198.190 (LAN kabel); laptop di WiFi -> "No route to host" -> jam Jetson tanpa RTC dibiarkan melenceng.  Ambang koreksi lama (`rtt<=30 ms ? 20 ms : 1,5 s`) juga tidak akan memperbaiki selisih 0,6 s pada rtt 37 ms.
Perbaikan: HOSTS = [LAN, 100.65.166.116 (Tailscale laptop)]; ambang = min(1,5 s, max(20 ms, rtt)).  Jam Jetson kini +0,007 s.  Skrip tersalin di tools/mrm1-timesync.jetson.py (aslinya /usr/local/bin/mrm1-timesync.py; cadangan ~mrm1/backups/mrm1-timesync.py.pre-hosts-20261123b).  "Transform data too old" dan "Reached the goal" kini nol di log; BELUM diuji ulang dengan goal.
Sisa risiko: scan tiba terlambat rata-rata 0,49 s (maks 2,4 s) lewat WiFi; "Message Filter dropping ... earlier than all data in the transform cache" masih ~20/menit (sudah ~10/menit sebelum misi).  Nav2 laptop = jalur lama (tanpa penjaga); bila TF basi, Nav2 bisa melaporkan sukses palsu: pemeriksaan pose di halaman Misi adalah satu-satunya pengaman.

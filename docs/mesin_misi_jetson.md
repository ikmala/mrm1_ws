# Mesin misi di Jetson (butir 10-12): status dan rancangan

Tujuan: misi berjalan di Jetson (tahan laptop putus); laptop hanya UI dan analisis.  Ditulis 2026-11-23.

## Keadaan awal (hasil survei)
- "Misi" tanaman yang ada = **pemindaian terpandu** (`plant_scan` = `rgbd_snapshot.main_plant_scan`, interaktif lewat stdin, pemandu YOLO di laptop; operator mengemudi).  Dijalankan gateway laptop (`PlantMissionManager`) sebagai subproses.
- Misi OTONOM (urutan stasiun + Nav2) baru ada di simulasi (`plant_sim/scripts/sim_mission.py`, termasuk `aisle_plan`); belum ada di paket yang bisa dipasang ke Jetson.
- Kamera: `zed2i_rgbd_publisher` di Jetson menerbitkan topik ROS lokal (RGB penuh, depth, camera_info) dan MENGALIRKANNYA ke laptop lewat Zenoh; laptop yang menyimpan gambar.
- Format capture yang dibaca analisis laptop: per frame `rgb_full.png`, `rgb.png` (di-resize ke ukuran depth, INTER_AREA), `depth_mm.png`, `depth_m.npy`, `camera_info.json`, `cloud.ply`; per tanaman `scan.json`
  (kunci yang dibaca: `station` (bawaan `depan`), `plant_id`, `sweep_id`, `view`, `tilt_deg`, `reference`).  Depth frame nyata lama = **552x311** (2208x1242 / 4), bukan 1104x621.

## Yang SUDAH ada (butir 11 dan 12, tahap A)
| Komponen | Isi |
|---|---|
| `mrm1-camera-local.service` | penerbit ZED TANPA Zenoh (`stream_enabled:=false`): topik lokal tetap terbit, nol trafik WiFi; `Conflicts=mrm1-camera-zenoh`; **tanpa [Install]**: tidak menyala saat boot |
| `mrm1-camera-zenoh.service` | **`disabled`** (tidak menyala sendiri saat boot; butir 12) |
| `mrm1-capture.service` (aktif saat boot) | `jetson_capture`: berlangganan topik ZED lokal, menyimpan atas perintah JSON; tidak menggerakkan apa pun |
| `capture_store.py` | format IDENTIK plant_scan, faktor depth bawaan 4, penulisan ATOMIK (`.tmp` lalu rename), `MANIFEST.json` (sha256), `cloud.ply` tidak ditulis di Jetson |
| `tools/pull_captures.py` (laptop) | tarik lewat rsync, verifikasi sha256 tiap frame, ambil ulang yang rusak sekali, laporkan yang tak terpulihkan, buat `cloud.ply`, hapus di Jetson HANYA dengan `--purge-remote-verified` dan hanya frame terverifikasi |

Data di Jetson: `~/mrm1_data/captures/<misi>/<plant_id>/<stempel>/`; pratinjau JPEG 320 px sesekali di `~/mrm1_data/preview/latest.jpg`.
**Perintah** (topik `/capture/command`, JSON): `{"cmd":"capture","id":"x1","mission":"M1","plant_id":"GHB-R2-01","count":3,"interval_s":1.0,"station":"depan","tilt_deg":55,"sweep_id":"sw1","view":"tengah","reference":true}` atau `{"cmd":"cancel"}`;
jawaban di `/capture/ack` (ok, error, folder, byte, detik, pose AMCL), status 1 Hz di `/capture/state`.
Aturan: hanya frame yang LEBIH BARU dari permintaan yang disimpan (kamera berhenti = galat, bukan frame basi); satu perintah pada satu waktu; menolak bila disk < 2 GB; nama divalidasi (tanpa path traversal); pose robot (AMCL) dan umurnya dicatat di `scan.json`.

## Pengujian
- 18 tes `capture_store` (format, ekuivalensi piksel dengan algoritme plant_scan, skala intrinsik, manifes dan deteksi manipulasi, atomik, nama, awan titik), 28 tes `jetson_capture` (parse perintah dan integrasi dengan penerbit kamera palsu di domain ROS terisolasi: frame baru, kamera mati, kamera berhenti di tengah, sibuk, batal, disk penuh), 14 tes `pull_captures` (rsync lokal: idempoten, berkas terpotong, korupsi senyap yang tak terlihat rsync, korupsi di sumber, `.tmp`, penghapusan aman); uji mutasi tertangkap.
- **Kamera ZED sungguhan di Jetson** (robot di ruang kontrol, tanpa gerak): capture 1 dan 2 frame; RGB 2208x1242, depth 552x311 (sama dengan data nyata lama, intrinsik hampir sama), 0,65 s dan 4,2 MB per frame set; manifes utuh; ditarik lewat Tailscale dan `cloud.ply` dibuat (jumlah titik = titik depth valid); penghapusan terverifikasi membersihkan Jetson; skema `camera_info.json` dan berkas sama dengan frame nyata lama (hanya tambahan `depth_factor` dan `MANIFEST.json`).

## Batas klaim
- **Gambar uji hampir hitam** (rata-rata piksel 5/255; lensa tertutup/ruang kontrol gelap): jalur capture teruji benar, tetapi KUALITAS gambar greenhouse (eksposur, fokus, cahaya) belum diverifikasi.
- Analisis YOLO/semantic belum dijalankan pada frame buatan Jetson; kecocokan skema/ukuran saja yang dibuktikan.
- Tidak ada pemandu YOLO saat capture otonom (di plant_scan, pemandu memberi umpan balik langsung); kualitas baru terlihat setelah analisis di laptop (perlu strategi ulang-kunjung).
- Servo tilt: capture hanya MENCATAT perintah tilt terakhir (`/camera/ds3218/angle`); penggerakan servo oleh mesin misi belum dibangun.
- Status `failed` pada kamera setelah dihentikan = kode keluar 1 node ZED saat SIGINT (kosmetik; sengaja tidak disamarkan agar crash sungguhan tetap terlihat).

## Yang BELUM dibangun
**Tahap B: mesin misi otonom di Jetson** (urutan stasiun dari registry; port `aisle_plan`; tiap stasiun: goal terjaga -> tunggu tiba (AMCL dalam toleransi) -> tilt servo -> tunggu tenang -> capture -> cek ack -> lanjut;
timeout dan deteksi macet per stasiun; berhenti saat penjaga TRIPPED/HOLD berkepanjangan; TIDAK PERNAH menerbitkan perintah gerak sendiri: hanya lewat endpoint goal terjaga dan syarat ARM operator).
**Status misi persisten:** log peristiwa JSONL append-only + snapshot atomik di `~/mrm1_data/missions/<nama>/`; setelah restart/reboot status `interrupted`; **tidak pernah bergerak sendiri setelah reboot**: operator harus memverifikasi pose dan mengonfirmasi lanjut.
**Tahap C:** arm IK, `soil_target`, dan misi tanah (subsistem terpisah, masih di laptop).  **Tahap D:** UI misi (progres stasiun, pratinjau JPEG, tombol tarik data), dan pemandu mutu.
**Keputusan yang dibutuhkan dari operator sebelum tahap B:** (1) apakah pemindaian terpandu `plant_scan` tetap dipertahankan berdampingan; (2) urutan stasiun/tilt standar (depan + seberang? sapuan 45/85/115?); (3) strategi mutu tanpa pemandu (ambil lebih banyak frame lalu pilih, atau kunjungi ulang).

## Keputusan operator 2026-11-23 dan temuan survei
1. **plant_scan**: "kalau tidak dipakai hapus".  Hasil survei: MASIH dipakai (`arm_plant_mission`, `plant_mission.py` di dashboard, `SoilMissionView.jsx`, `semantic_plant_map`, `plant_density_offline`, dan formatnya dipakai `capture_store`).  TIDAK dihapus; dihapus hanya setelah misi otonom Jetson menggantikannya dan analisis laptop tidak lagi bergantung padanya.
2. **Urutan stasiun dan tilt = mengikuti laptop**: tilt bidik `aim_tilt` 55; sapuan 3 sudut (bawah/tengah/atas, mis. 45,85,115; `view_name` = bawah/tengah/atas), 1 frame per sudut, `reference` = sudut pertama; servo kembali ke `aim_tilt`; jarak target polybag 0,8 m.
3. **Strategi kualitas = mengikuti laptop** (pemandu YOLO sebelum capture): polybag target = barisan terdepan, paling tengah; syarat PAS: jarak 0,8 m +- toleransi, geser lateral <= 10 cm, polybag utuh di gambar, lantai terdeteksi di depth; harus PAS 2 frame berturut-turut baru sapuan dimulai.  Di laptop manusia yang menggeser robot sampai PAS; di misi otonom pemeriksaan yang sama harus dijalankan di stasiun, dan bila tidak PAS: koreksi kecil lewat goal terjaga atau tandai stasiun "perlu dikunjungi ulang".
4. **Kecepatan Nav2**: operator mengizinkan tetap cepat, bahkan dipercepat.  Kecepatan EFEKTIF dibatasi penjaga (0,25 m/s lurus, 0,8 rad/s) dan ini TIDAK diubah tanpa uji: menaikkan batas penjaga = keputusan keselamatan yang harus diuji bertahap di lantai dengan e-stop (0,25 -> 0,35 -> 0,5), bukan sekadar mengubah angka.  Nav2 `max_vel_x` 0,6 dibiarkan.

## Prasyarat teknis tahap B yang ditemukan
- Pemandu YOLO di stasiun butuh model dan runtime di Jetson: ada `~/models/yolov8m-seg-fp16.engine` dan `~/models/melon_4cls/best-fp16.engine`, tetapi `ultralytics` TIDAK ada di python sistem Jetson (kemungkinan hanya di venv AI; harus diverifikasi).  Pemandu laptop memakai kelas COCO 2 (`classes=[2]`) dari yolov8m-seg; perlu dicek model mana yang sebenarnya mendeteksi polybag.
- Jarak/lateral memakai depth dan `fit_ground_plane` dari `mrm1_semantic_mapping`; modul itu harus tersedia di Jetson.

## Tahap B, inti mesin misi (2026-11-23): SUDAH ADA, belum terpasang ke robot
`mission_plan.py` (port IDENTIK `aisle_plan` laptop, diverifikasi pada registry nyata 25 tanaman; `split_goal` <= 5 m per sub-goal; sapuan 45/85/115 lalu kembali 55) dan `mission_engine.py` (mesin keadaan murni + penyimpanan persisten `events.jsonl` + `mission.json` atomik).
Antarmuka yang disuntikkan: `nav` (send_goal, pose, goal_active, cancel, guard_state), `capture` (capture(cmd) -> ack), `tilt` (set_tilt).  21 tes dengan dunia palsu; uji mutasi pada cek penjaga, interrupted-saat-muat, konfirmasi operator, frame tidak diulang, start tanpa ARM: semuanya tertangkap.
Perilaku: goal hanya lewat `nav.send_goal` (endpoint goal terjaga); penjaga bukan ARMED/ACTIVE -> goal dibatalkan, misi `paused`; stasiun ditolak/macet/waktu habis -> `skipped` dengan alasan, misi lanjut; setelah reboot misi `running` dimuat sebagai `interrupted` dan hanya jalan bila operator ARM + `resume(confirmed=True)`.
**Catatan desain yang jujur:** "misi tahan laptop putus" hanya berarti STATUS misi selamat.  Detak jantung operator tetap dibutuhkan penjaga: laptop/UI putus -> penjaga TRIPPED -> robot berhenti dan misi `paused` sampai operator kembali, ARM, dan melanjutkan.  Ini disengaja (pengaman putus-hubungan).
**Belum ada:** adaptor ROS/HTTP nyata (nav -> endpoint goal terjaga + status goal, capture -> /capture/command, tilt -> servo DS3218 /camera/ds3218/angle), layanan systemd, endpoint `/api/mission/*`, tampilan UI, pemandu kualitas YOLO di stasiun, dan uji di simulasi Nav2 dan robot.  Batasan: `split_goal` memakai garis lurus (tidak menjamin bebas rintangan; goal ditolak penjaga = stasiun dilewati).

## Adaptor dan endpoint misi (2026-11-23): TERPASANG di Jetson, belum pernah dijalankan dengan gerak
`backend/mrm1_dashboard/mission_service.py` (repo ~/MRM1): `NavAdapter` (goal lewat NavOperator = geofence + ARMED/ACTIVE + 6 m; menunggu goal lama bersih via `/auto/nav_goals`; pose AMCL+yaw dari snapshot penjaga, kini membawa `yaw_deg`), `CaptureAdapter` (`/capture/command` + ack berdasarkan id; kamera harus melapor segar), `TiltAdapter` (servo DS3218; gerbang ARM servo dibuka operator saat mulai/lanjut misi dan DITUTUP saat jeda/selesai/galat), `MissionService`.
Endpoint (gateway Jetson, port 9091; proxy laptop `/api/mission/*` dengan daftar putih): `GET status|list`, `POST plan|start|resume|pause|abort`.  `start` dan `resume` butuh `confirmed:true`, penjaga ARMED/ACTIVE, dan kamera lokal menyala; `abort` tanpa prasyarat; id misi divalidasi.  Misi berstatus running yang tertinggal saat gateway restart dimuat sebagai `interrupted`.
Dinyalakan lewat parameter `mission_engine_enabled` (bawaan MATI, drop-in 70-mission.conf); `tools/deploy_mission_jetson.py`.  Modul inti dimuat dari BERKAS dengan nama paket pribadi karena workspace produksi Jetson punya `mrm1_mobile` lama yang menutupi (gateway sempat crash-loop karena ini; ada tes regresi).
Uji: 14 tes layanan (+ mutasi tertangkap), 3 tes deploy, 2 tes proxy; 255 tes backend lulus.  LIVE di Jetson tanpa gerak: `plan` dari registry nyata = 25 stasiun (sama dengan laptop); start tanpa konfirmasi 400; start dikonfirmasi saat DISARMED 409; resume sebelum mulai 409; id berbahaya 400; abort 200.
**Belum:** proxy laptop aktif setelah laptop restart (`sudo systemctl restart mrm1-dashboard-laptop`), tampilan UI misi, uji dengan Nav2 simulasi, uji dengan gerak nyata, pemandu YOLO, mulai kamera dari endpoint (kamera harus dinyalakan `systemctl start mrm1-camera-local`; belum ada cara dari jauh tanpa sudo), dan `home` kosong bila belum ada pose AMCL saat `plan` (misi tidak kembali ke home).

## Kamera dashboard OFF: penerima laptop tertinggal satu versi protokol (2026-11-23)
Gejala: kamera menyala di Jetson (3,3 fps), sambungan Zenoh tersambung dan 46 MB diterima laptop, tetapi dashboard "OFF / Menghubungkan stream"; penerima tidak menerbitkan satu pesan pun.
Penyebab (dibuktikan dengan pendengar Zenoh diagnostik di port 7447): pengirim Jetson memakai protokol **RGD3** (RGD2 + `pitch` IMU, +8 byte header) sedangkan penerima laptop hanya mengenal **RGD2** dan membuang SETIAP paket TANPA peringatan (`return` diam-diam pada magic/panjang tidak cocok).  26 dari 26 paket ditolak (magic_salah, panjang_beda).
Perbaikan: `rgbd_zenoh_receiver.py` kini mengurai RGD2 dan RGD3 (`parse_header`, `decode_payload`), menyimpan `camera_pitch_deg`, dan SETIAP penolakan memberi peringatan beralasan.  14 tes `test_rgbd_zenoh_receiver_protocol.py`, 3 mutasi tertangkap.  Gambar tiba 5 detik setelah penerima dimulai ulang (greenhouse, terang, rata-rata piksel 113).
Pelajaran: salinan laptop dan Jetson `mrm1_perception` sudah menyimpang (md5 beda; penerbit laptop masih RGD2).  Pemeriksa drift laptop-Jetson (butir 17) perlu dibuat.  Penerbit ZED di salinan laptop belum diperbarui.
Beban jaringan: aliran kamera ~470 KB/s (~3,7 Mbit/s, ~1,7 GB/jam lewat tethering HP): matikan kamera bila tidak dipakai.

## Tahap 1 "semua di Jetson, laptop = aplikasi" (2026-11-23): SELESAI dan teruji
Titik pulih sebelum tahap ini: `~/backups/titik_pulih_20261123_1424/` (git tag `titik-pulih-20261123` di mrm1_ws dan MRM1; PULIHKAN.md).
Prinsip: aplikasi desktop (AppImage) membawa UI sendiri dan hanya memanggil API/WebSocket gateway; Jetson TIDAK menyajikan halaman web.  Alamat gateway = Pengaturan (preset "Jetson langsung" atau "Jetson: Tailscale lalu LAN"; beberapa alamat dipisah koma dicoba berurutan).
Ditambahkan: `GET /api/version` di kedua peran (api_version, min_app_api, role, features); aplikasi membandingkan dengan APP_API_VERSION dan menampilkan banner (versi tak cocok atau "terhubung langsung ke Jetson"); `GET /api/nav/map` (peta + geofence) di gateway Jetson sehingga Nav Terjaga bekerja tanpa laptop; saat gateway = Jetson, halaman yang masih butuh laptop diberi label "laptop" dan diganti pemberitahuan, dan Nav Terjaga dibuka otomatis.
Bukti ujung-ke-ujung (Chrome sungguhan via DevTools, aplikasi hasil build): (1) ke Jetson: terhubung, banner, peta, geofence hijau, penjaga DISARMED, detak jantung 35 ms; (2) Jetson + ?view=camera: pemberitahuan "Kamera belum tersedia di gateway Jetson"; (3) gateway laptop lama: banner "tidak punya /api/version"; (4) jalur pertama tak terjangkau -> otomatis ke Jetson.
Beban Jetson: gateway 25,8% CPU tanpa klien, 28,3% dengan satu klien aplikasi (+2,5 poin); load ~2, suhu 65 C (kamera mati; 73 C saat kamera menyala 266% CPU).  Tes: 261 backend + 36 frontend.
Belum (tahap berikutnya): halaman lama (Dashboard, Misi Terpadu, Navigasi lama, Teleop, Kamera, Semantic, Peta & Tanaman) masih butuh gateway laptop; telemetri edge baru berisi pose odometri (belum scan/peta/AMCL); UI misi stasiun Jetson belum ada; kamera lokal + pratinjau kecil; IK/soil_target/TF di Jetson; analisis semantic.

## Tahap 2 (2026-11-23): halaman Misi Stasiun + kamera lokal: SELESAI sebagian
Backend (Jetson, gateway edge): `camera_local.py` (`/api/camera/local/{state,start,stop,preview.jpg}`; kamera ZED sebagai PROSES ANAK gateway, `stream_enabled:=false`, tanpa sudo, tidak menyala saat boot, satu penerbit saja, berhenti saat gateway berhenti), `/api/mission/plants`, fitur `local_camera` di `/api/version`.
Frontend: halaman **Misi Stasiun** (`features/stationMission`): kamera + pratinjau, pemilih tanaman per baris, rencana, jalankan/jeda/lanjut/BATAL, daftar stasiun, peristiwa.  Aturan tombol murni dan teruji (9 tes): mulai/lanjut butuh penjaga ARMED/ACTIVE + kamera siap + EMPAT butir konfirmasi keselamatan; BATAL tidak pernah dikunci selama misi belum final.
Uji langsung di Jetson (Chrome sungguhan, tanpa gerak): rencana 25 stasiun; mulai tetap terkunci walau semua konfirmasi dicentang karena penjaga DISARMED; batal -> "Dibatalkan".  Siklus kamera via API: frame pertama ~15-20 s, pratinjau 320x180 segar, start kedua 409, TANPA koneksi Zenoh, CPU penerbit ~90-104% (vs 266% saat streaming).
**MASALAH TERBUKA:** laju gambar kamera lokal turun ke ~0,2 Hz (3 gambar/15 s) beberapa menit setelah dinyalakan (awalnya < 1 s antar frame); `camera_ok` (frame < 2 s) berkedip.  Penyebab BELUM diketahui (dugaan: pesan RGB 2208x1242 lewat DDS, GIL penerbit Python, termal 67-73 C).  Misi nyata bergantung pada ini; selidiki dulu (laju segera setelah start vs sesudah menit, mode ZED/resolusi, transport DDS) sebelum misi stasiun dijalankan.
Belum: misi stasiun BELUM pernah dijalankan dengan gerak; telemetri scan/AMCL di gateway Jetson (TF statis laser tidak ada di Jetson, jadi `_on_scan` berhenti diam-diam); halaman lama masih butuh laptop.

## Laju kamera lokal 0,6 Hz: PENYEBAB DITEMUKAN dan DIPERBAIKI (2026-11-23)
Gejala: kamera lokal menerbitkan ~0,2-0,6 Hz (bukan ~15 Hz); capture 2 frame butuh 12,7 s; `camera_ok` berkedip.
Penyelidikan (tiap hipotesis diukur, bukan ditebak): GPU 0% dan thread utama penerbit 97% CPU -> terkunci pekerjaan CPU, bukan jaringan; alat ukur yang menjalankan ZED SDK sendiri per langkah: grab 5-10 ms, retrieve BGR 8-11 ms, serialisasi 3,7 ms, **`msg.data = array.tobytes()` 1.338 ms** (8 MB, rclpy Humble); `array.array('B')` 1,2 ms dengan isi identik.  DDS lokal tidak bermasalah (penerbit/pelanggan buatan 8 MB: publish() 8,5 ms, 9,6 Hz); USB kamera 5000 Mbit/s (USB 3), terpisah dari ponsel (bus USB 2).
Perbaikan: `_image_msg` di `zed2i_rgbd_publisher.py` memakai `array.array('B').frombytes(memoryview(...))` (sama seperti `zed_v4l2_stereo_publisher.py` yang sudah memakainya).  Hasil: RGB 11,4-12,4 Hz (dari 0,6), RGB+depth 11-12 Hz masing-masing; capture 2 frame 1,05 s (dari 12,7 s); stabil 2 menit (`camera_ok` selalu True, umur frame 0,01-0,27 s); thread utama penerbit 46% (dari 97%).  Tes regresi `src/mrm1_perception/test/test_image_msg_speed.py` (byte identik + batas waktu 250 ms/8 MB; mutasi ke jalur lama tertangkap).
**Jebakan penerapan:** proses kamera di Jetson memuat SALINAN TERPASANG `~/mrm1_ws/install/mrm1_perception/lib/python3.10/site-packages/mrm1_perception/` (bukan symlink ke src): menyalin ke `src` saja TIDAK berpengaruh (pengukuran "sesudah perbaikan" pertama saya sebenarnya masih kode lama).  Pasang ke salinan terpasang atau `colcon build --packages-select mrm1_perception`.  Cadangan: `~mrm1/backups/zed2i_rgbd_publisher*.pre-arrayfix-20261123`.
Salinan laptop `src/mrm1_perception` kini disamakan dengan Jetson (RGD3, IMU pitch, impor Zenoh).

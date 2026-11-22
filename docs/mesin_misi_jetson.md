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

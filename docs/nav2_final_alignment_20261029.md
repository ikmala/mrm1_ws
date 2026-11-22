# Nav2: perbaikan putaran akhir, 29 Oktober 2026

Kegagalan GHB-R1-01: posisi sudah dekat tujuan, yaw belum sesuai, kemudian
controller berulang kali `Failed to make progress` hingga recovery habis.

Dua penyebab yang dibuktikan:

1. `SimpleProgressChecker` memerlukan perpindahan 0,5 m dalam 10 s;
   rotasi di tempat tidak memenuhi kriteria tersebut.
2. Uji tujuan sama: perintah -0,211 rad/s tidak menghasilkan perubahan
   encoder selama 12 s. Uji dibatalkan. Pulsa -0,40 rad/s menghasilkan
   -7,14° (arah konsisten), menunjukkan perintah awal terlalu kecil untuk
   menggerakkan basis pada kondisi pengujian tersebut.

Perbaikan hanya pada override launch `remote_nav2.launch.py`:

- Plugin `nav2_controller::PoseProgressChecker`.
- Progres: translasi 0,05 m ATAU rotasi 0,10 rad, allowance 20 s.
- DWB `min_speed_xy=0.02`, `min_speed_theta=0.40`.
- Batas kecepatan maksimum tetap 0,25 m/s dan 0,8 rad/s.

Kedua batas minimum DWB perlu diisi karena pemeriksaan combined speed
menolak kandidat ketika kecepatan translasi dan rotasi sama-sama di bawah
ambang. Sumber upstream Humble:
https://github.com/ros-navigation/navigation2/blob/humble/nav2_dwb_controller/dwb_plugins/src/xy_theta_iterator.cpp
Batas minimum rotasi tidak ditambahkan sesudah perencanaan di gateway/motor:
DWB harus merencanakan lintasan pada kecepatan yang akan benar-benar dikirim.

## Uji fisik

Robot memakai posisi terakhir. Estimasi map pose disimpan sebelum memuat ulang
Nav2; tidak direset ke titik awal peta. Tujuan GHB-R1-01:
(-0,12507; -1,32936), yaw 108,776°.

Toleransi yaw diperketat sementara menjadi 5° untuk pengujian. Hasil:

- Action status 4 / SUCCEEDED, log `Reached the goal!`.
- Posisi akhir (-0,09741; -1,33419), jarak tujuan sekitar 0,028 m.
- Yaw akhir 111,712°, galat -2,936°.
- Odometri kecepatan linear dan angular sama-sama 0 setelah uji.
- Toleransi yaw dikembalikan ke 0,25 rad seusai uji.
- Tidak ada scan atau penancapan sensor dalam uji ini.

Bukti: `hasil/nav2_validation_20261029/`.
Backup launch: `backup_20261029_nav2_progress/remote_nav2.launch.py`.

Ini memverifikasi pendekatan/putaran akhir pada satu lokasi dan kondisi lantai;
belum merupakan validasi navigasi penuh semua tanaman atau kalibrasi motor
untuk semua beban/permukaan. Nilai `safety.nav2_motion_enabled=false` dan teks
review-only pada API gateway adalah metadata lama: kode gateway saat ini
meneruskan `/cmd_vel` Nav2 melalui kanal TCP saat operator mengaktifkan kontrol.

# Pindah ke laptop baru (dibuat 2026-11-27)

Arsitektur yang dipakai: **laptop = otak** (gateway dashboard :9091, Nav2, semantic, IK, target tanah, aplikasi MRM);
**Jetson = driver dan sensor** (motor, lengan, lidar, kamera ZED, servo kamera ESP32, gateway edge :9091).
Lihat `docs/catatan_perubahan_20261123_27.md` untuk riwayat terakhir.

## 1. Isi arsip

| Arsip | Isi | Dikecualikan (dibuat ulang) |
|---|---|---|
| `mrm1_ws.zip` | workspace ROS 2 + riwayat git, `captures/`, `hasil/`, `maps/`, `config/`, `docs/`, `tools/` | `build/`, `install/`, `log/` |
| `MRM1.zip` | aplikasi MRM (frontend Electron/React) + gateway `mrm1_dashboard` (backend) + riwayat git | `node_modules/`, `release/`, `dist/` |
| `model_ai.zip` | bobot YOLO melon (`seg_yolov8m2`, `seg_yolov8s_v1_gpu`), `mobile_sam.pt`, `sam_vit_b_01ec64.pth`, unit systemd laptop | |

Ekstrak ke folder rumah dengan nama pengguna yang sama (`/home/ais`) bila bisa. Jika nama pengguna berbeda,
ganti semua `/home/ais` di unit systemd dan `config/` (`grep -rn /home/ais ~/mrm1_ws/config`).

Letak model setelah ekstrak (dipakai kode apa adanya):
- `~/grasp_ws/runs/melon_4cls/seg_yolov8m2/weights/best.pt` (model YOLO misi, YOLOv8**m**-seg 4 kelas)
- `~/grasp_ws/runs/melon_4cls/seg_yolov8s_v1_gpu/weights/best.pt`
- `~/plant_ws/models/mobile_sam.pt` (mode semantic MobileSAM)
- `~/models/sam_vit_b_01ec64.pth` (jalur SAM lama, opsional)

## 2. Pasang perangkat lunak
1. Ubuntu 22.04 + ROS 2 Humble (`ros-humble-desktop`, `ros-humble-navigation2`, `ros-humble-nav2-bringup`,
   `ros-humble-rmw-cyclonedds-cpp`, `ros-humble-rosbag2`, `ros-humble-rosbag2-storage-default-plugins`,
   `ros-humble-web-video-server`, `ros-humble-slam-toolbox`).
2. Python: `pip install --user fastapi uvicorn eclipse-zenoh==1.10.1 open3d opencv-python` dan
   `pip install --user ultralytics==8.3.234 torch torchvision` (versi CUDA sesuai GPU laptop baru).
   Jangan upgrade `pytest` sistem (merusak `launch_testing` Nav2).
3. Node.js 20 + npm (untuk membangun aplikasi MRM).
4. Tailscale: `sudo tailscale up`, masuk akun yang sama dengan Jetson (`mrm1-jetson`, 100.124.25.87).

## 3. Build
```bash
cd ~/mrm1_ws && source /opt/ros/humble/setup.bash
ln -sfn ~/MRM1/backend src/mrm1_dashboard     # gateway dashboard = repo MRM1/backend
colcon build --symlink-install
cd ~/MRM1/frontend && npm install && npm run desktop:build
mkdir -p ~/.local/opt/mrm && cp release/MRM-0.2.0.AppImage ~/.local/opt/mrm/MRM.AppImage
```

## 4. Layanan gateway laptop
Salin `mrm1-dashboard-laptop.service` (di `model_ai.zip`) ke `/etc/systemd/system/`, lalu
`sudo systemctl daemon-reload && sudo systemctl enable --now mrm1-dashboard-laptop`.
Cek: `curl -s localhost:9091/api/version`. Aplikasi MRM: Pengaturan -> preset **Laptop ini** (`ws://127.0.0.1:9091`).

## 5. WAJIB: alamat laptop yang tertanam di Jetson
Jetson mengirim telemetri, kamera, dan jam ke alamat laptop LAMA. Laptop baru punya IP Tailscale dan LAN berbeda,
jadi semua di bawah harus diganti ke IP laptop baru (cek `tailscale ip -4`):

| Berkas / layanan (Jetson) | Parameter | Nilai lama |
|---|---|---|
| `mrm1_mobile/telemetry_tcp.py` (`mrm1-telemetry-sender`) | `telemetry_hosts` | `100.65.166.116` |
| `mrm1_mobile/teleop_tcp_client.py` (`mrm1-teleop-tcp-client`) | `teleop_hosts` | `100.65.166.116` |
| `mrm1_arm/arm_tcp_client.py` (`mrm1-arm-tcp-client`) | `arm_hosts` | `100.65.166.116` |
| `mrm1_perception/zed2i_rgbd_publisher.py`, `zed_v4l2_stereo_publisher.py` | `zenoh_connect` | `tcp/192.168.198.190:7447`, `tcp/100.65.166.116:7447` |
| `/usr/local/bin` / `mrm1-timesync` (`backend/deploy/jetson/timesync/mrm1-timesync.py`) | `HOSTS` | `192.168.198.190`, `100.65.166.116` |

Ubah salinan **src dan install** di Jetson (paket Python tidak semua symlink), lalu
`sudo systemctl restart mrm1-telemetry-sender mrm1-teleop-tcp-client mrm1-arm-tcp-client mrm1-timesync mrm1-web-gateway`.
Di laptop: `config/connection.json` dan `MRM1/backend/deploy/laptop/cyclonedds-wifi.xml` memuat IP laptop lama / Jetson.
Verifikasi di laptop baru: `ros2 topic hz /remote/scan` (~9 Hz) dan `/remote/odom` (~20 Hz) dengan
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/mrm1_ws/config/cyclonedds_laptop.xml ROS_DOMAIN_ID=7`.

## 6. Uji tanpa menggerakkan robot
1. `bash ~/mrm1_ws/tools/run_all_tests.sh`.
2. Aplikasi: Misi Terpadu -> Siapkan sistem; semua lencana hijau kecuali Nav2/Basis/Arm.
3. Halaman Kamera: tilt servo bergerak (lencana servo memakai `servo_health` dari Jetson).
4. `python3 tools/bandingkan_semantic.py <sesi lama>` untuk memastikan YOLO dan MobileSAM jalan di GPU baru.
Baru setelah itu Nav2 + uji rute, dengan e-stop di tangan.

# mrm1_ws

Workspace ROS 2 Humble robot MRM1 / GH-SR (mobile manipulator greenhouse melon).

**Arsitektur yang dipakai (sejak 2026-11-26): laptop = otak.** Laptop menjalankan gateway dashboard (:9091), Nav2,
semantic map, IK, target tanah, dan aplikasi MRM. Jetson Orin Nano (`mrm1-jetson`, Tailscale 100.124.25.87,
LAN 192.168.198.199) menjalankan driver motor/lengan, lidar, kamera ZED (Zenoh ke laptop), servo kamera ESP32, dan gateway edge.
Percobaan "semua di Jetson" (23-26 Nov) diarsipkan: `docs/arsitektur_jetson_penuh.md`.

Dokumen utama:
- `docs/PINDAH_LAPTOP_BARU.md` -- memasang di laptop baru (termasuk alamat yang harus diganti di Jetson)
- `docs/catatan_perubahan_20261123_27.md` -- perubahan terakhir
- `SOP_misi_scan_tanaman.md`, `docs/prosedur_uji_robot.md`, `docs/siap_produksi.md`

## Paket

| Paket | Isi |
|---|---|
| `mrm1_description` | URDF/xacro + mesh |
| `mrm1_algorithms` | algoritma murni (IK, smoother, filter), tanpa ROS |
| `mrm1_mobile` | basis: telemetri TCP, teleop TCP, Nav2 (`config/nav2_params.yaml`) |
| `mrm1_arm` | lengan, IK, **worker misi `arm_plant_mission`**, `soil_target` |
| `mrm1_perception` | kamera ZED (Zenoh), bridge servo ESP32 |
| `mrm1_semantic_mapping` | snapshot RGB-D, `plant_density_offline` (YOLO / MobileSAM), `semantic_plant_map` |
| `mrm1_dashboard` | symlink ke `~/MRM1/backend` (gateway REST+WebSocket :9091) |
| `mrm1_firmware` | kode mikrokontroler (bukan paket ROS) |

## Build dan tes
```bash
source /opt/ros/humble/setup.bash && cd ~/mrm1_ws && colcon build --symlink-install && source install/setup.bash
bash tools/run_all_tests.sh
```
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` / `-p no:anyio` wajib untuk pytest (bentrok plugin anyio vs pytest 6.2.5 bawaan ROS;
jangan upgrade pytest sistem).

## Data
- `captures/<sesi>/` foto RGB-D per tanaman + `semantic_map/` (mode semantic tercatat di `semantic_map.json`)
- `hasil/soil_missions/<id>/` status, CSV, jejak, `diag.json`, **`rosbag/`** (rekaman otomatis tiap misi)
- `maps/` peta Nav2 + registri tanaman (`peta_Greenhouse_plants.json`)

## Alat (`tools/`)
- `putar_ulang_misi.sh <id_misi> [kecepatan]` -- putar ulang rosbag misi di RViz (domain 42)
- `bandingkan_semantic.py <id_sesi>` -- YOLOv8-seg vs MobileSAM pada foto yang sama
- `backup_push.sh` -- dorong kedua repo ke cadangan git di Jetson
- `run_all_tests.sh`, `robot_preflight.py`, `kembali_ke_laptop.jetson.sh`

## Kinematik lengan (proposal TA Bab 3.3)
Rumus: `src/mrm1_algorithms/mrm1_algorithms/arm_kinematics.py`; perhitungan: `docs/perhitungan_kinematik_lengan.md`
(`python3 tools/gen_arm_calc.py > docs/perhitungan_kinematik_lengan.md`).

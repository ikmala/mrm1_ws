# tools/

Skrip operasi/dev; bukan paket ROS (tidak ikut `colcon build`).

| Alat | Fungsi |
|---|---|
| `putar_ulang_misi.sh <id_misi> [kecepatan]` | putar ulang rosbag misi di RViz (`putar_ulang_misi.rviz`), domain ROS 42 |
| `bandingkan_semantic.py <id_sesi>` | YOLOv8-seg vs MobileSAM pada foto sesi yang sama -> `banding_segmentasi.csv` |
| `backup_push.sh` | dorong `mrm1_ws` dan `MRM1` ke cadangan git di Jetson (`~/git_backup`) |
| `run_all_tests.sh` | semua tes (backend, worker, frontend) |
| `robot_preflight.py` | pra-cek GO/NO-GO sebelum menggerakkan robot |
| `robot_bench.py` | uji bangku (roda diangkat) |
| `kembali_ke_laptop.jetson.sh` | (Jetson, sudo) kembali dari "semua di Jetson" ke arsitektur laptop |
| `mrm1-timesync.jetson.py` | sinkron jam Jetson dari laptop (berisi IP laptop -- ganti saat pindah laptop) |
| `plant_registry.py`, `pull_captures.py`, `revalidate_soil.py`, `lihat_semantic_map.sh` | registri tanaman, tarik capture, validasi ulang tanah, lihat peta |
| `gen_arm_calc.py` | membuat `docs/perhitungan_kinematik_lengan.md` |

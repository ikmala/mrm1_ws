# mrm1_ws

Workspace ROS2 Humble untuk robot MRM1 (mobile manipulator).

## Struktur package

| Package            | Isi |
|---------------------|-----|
| `mrm1_description`  | URDF/xacro + mesh. Tanpa logic. |
| `mrm1_algorithms`    | Algoritma murni (path smoother, IK, filter) -- **tanpa dependency ROS**, bisa di-unit-test tanpa node. |
| `mrm1_msgs`          | Custom msg/srv/action. |
| `mrm1_mobile`        | Node & launch khusus mobile base (nav2, odom bridge, scan filter). |
| `mrm1_arm`           | Node & launch khusus arm. |
| `mrm1_perception`    | Integrasi kamera (ZED SDK) + YOLO. |
| `mrm1_bringup`       | Integrasi & launch utama (real + sim). Satu-satunya yang "tahu semua". |
| `mrm1_firmware`      | Kode mikrokontroler (.ino) -- bukan package ROS (`COLCON_IGNORE`). |
| `mrm1_dashboard`     | Gateway REST+WebSocket (:9091) untuk dashboard Electron MRM1 Monitor. |

`mobile`/`arm`/`perception` tidak saling depend satu sama lain, supaya bisa
dites terpisah tanpa harus menyalakan seluruh stack.

## Build

```bash
source /opt/ros/humble/setup.bash
cd mrm1_ws
colcon build --symlink-install
source install/setup.bash
```

## Test algoritma (tanpa ROS)

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon test --packages-select mrm1_algorithms
colcon test-result --verbose
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` WAJIB sejak `mrm1_dashboard` ada (fastapi
nariknya `anyio`, yang pytest-plugin-nya butuh pytest>=7.2 -- bentrok sama
pytest 6.2.5 bawaan sistem/ROS; TIDAK upgrade pytest langsung karena itu
malah merusak `launch_testing`, dipakai paket Nav2).

## Kinematik lengan (proposal TA Bab 3.3)

- Rumus: `src/mrm1_algorithms/mrm1_algorithms/arm_kinematics.py` (Pers. 3.1-3.34, tanpa ROS).
- Node laptop: `ros2 run mrm1_arm arm_ik_node` (target `/arm/ik_target`, default
  `execute:=none` = hanya hitung) dan `ros2 run mrm1_arm arm_fk_verifier`.
- Perhitungan lengkap: `docs/perhitungan_kinematik_lengan.md`
  (generate ulang: `python3 tools/gen_arm_calc.py > docs/perhitungan_kinematik_lengan.md`).

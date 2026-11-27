# MRM1 semantic 3-D map (laptop)

> **Pembaruan 2026-11-27 -- jalur yang dipakai misi:** `plant_density_offline --segmenter {yolo|mobilesam}` lalu
> `semantic_plant_map --analysis {analysis_seg|analysis_mobilesam}`.
> - `yolo`: mask YOLOv8m-seg 4 kelas (daun, buah, polybag, tanah) langsung.
> - `mobilesam`: kotak YOLO melon -> MobileSAM (`~/plant_ws/models/mobile_sam.pt`, ganti dengan `MRM1_MOBILESAM`),
>   mengikuti `YoloPromptSam` repo plant-recon-viewpoints; mask daun disaring hijau HSV; prompt dibatch
>   (`MRM1_MOBILESAM_BATCH`, bawaan 8) supaya muat di GPU 4 GB.
> - Banding adil: `python3 ~/mrm1_ws/tools/bandingkan_semantic.py <id_sesi>`.
> Bagian di bawah (YOLO-World + SAM, Zenoh) adalah dokumentasi awal; alamat Zenoh laptop lihat `docs/PINDAH_LAPTOP_BARU.md`.

Paket ini tidak menjalankan inferensi pada Jetson. Ia menerima RGB, depth
teregistrasi, dan intrinsics dari ZED2i melalui Zenoh (bukan DDS
antar-mesin); melakukan deteksi kelas zero-shot dengan YOLO-World, membuat
mask presisi dengan SAM, memproyeksikan
mask ke 3-D, lalu membangun graph DBL-GNG **per kelas**.

Tidak ada RANSAC pada pipeline ini.

## Koneksi Jetson → laptop (Zenoh, tanpa DDS LAN)

Jetson (`zed2i_rgbd_publisher`, kamera HD2K) mem-publish key Zenoh
`mrm1/camera/rgbd` pada 2 Hz: RGB **resolusi penuh 2208×1242 dalam JPEG q90**
(~0,5 MB/frame) + depth milimeter terdesimasi ÷4 (`zlib`). Jetson *connect*
ke `tcp/192.168.198.190:7447` (LAN laptop) dan `tcp/100.65.166.116:7447`
(Tailscale) lewat parameter `zenoh_connect`; laptop *listen* di port 7447
melalui `rgbd_zenoh_receiver`. Bila IP laptop berubah, ubah `zenoh_connect`
di Jetson. Multicast scouting dimatikan di kedua sisi.

Dependensi (kedua mesin): `pip install --user eclipse-zenoh` (1.10.1).

Topik laptop dari receiver:

- `/semantic_transport/{rgb,depth,camera_info}`: RGB diperkecil ke ukuran
  depth (552×311), selaras piksel dengan depth -- untuk node SAM/semantic.
- `/semantic_transport/{rgb_full,camera_info_full}`: RGB 2K, diterbitkan hanya
  bila ada subscriber (tanpa subscriber JPEG didekode reduced, lebih ringan).

DDS hanya dipakai lokal di laptop antara receiver dan node semantic, serta
lokal di Jetson untuk dashboard. Payload kamera tidak melewati DDS jaringan.

Uji receiver tanpa inferensi:

```bash
source /opt/ros/humble/setup.bash
source ~/mrm1_ws/install/setup.bash
ros2 run mrm1_semantic_mapping rgbd_zenoh_receiver
ros2 topic hz /semantic_transport/depth
```
## Dependensi laptop

Instal di virtual environment/lingkungan Python laptop, bukan di Jetson:

```bash
python3 -m pip install ultralytics segment-anything
```

Unduh checkpoint SAM ViT-B secara manual ke `~/models/`, kemudian isi
`sam_checkpoint` dalam `config/semantic_mapping.yaml`. Simpan checkpoint
YOLO-World (`yolov8s-worldv2.pt`) di root `~/mrm1_ws/`; model ini dipakai
hanya di laptop untuk memberi kotak kelas kepada SAM.

## Build dan jalankan

```bash
cd ~/mrm1_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mrm1_semantic_mapping --symlink-install
source install/setup.bash
ros2 launch mrm1_semantic_mapping semantic_mapping.launch.py
```

RViz:

- `PointCloud2`: `/semantic_map/pointcloud`
- `MarkerArray`: `/semantic_map/dbl_gng/graph`

Set `Fixed Frame` ke `map`. Jika transform `map -> camera_color_optical_frame`
belum tersedia, node secara aman menampilkan cloud dalam frame kamera dan tidak
mencampurkannya dengan cloud dalam frame `map`.

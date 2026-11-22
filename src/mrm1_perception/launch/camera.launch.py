"""Kamera MRM1 (ZED 2i) + web_video_server (MJPEG HTTP :8080).

  ros2 launch mrm1_perception camera.launch.py mode:=simulasi
  ros2 launch mrm1_perception camera.launch.py mode:=real

mode=simulasi: fake_camera_pub (pola warna sintetis) menggantikan ZED SDK
sungguhan -- topic SAMA (/zed/zed_node/rgb/color/rect/image) supaya
web_video_server & dashboard tidak perlu tahu bedanya.
mode=real: zed_v4l2_stereo_publisher (V4L2 mentah + rektifikasi stereo
manual lewat OpenCV, BUKAN ZED SDK), menerbitkan RGB rectified + depth
teregistrasi + CameraInfo pada topic SAMA yang dulu dipakai publisher ZED
SDK. Topic RGB lama dashboard tetap dipublish agar UI tidak perlu berubah.
nvargus-daemon di Jetson ini (L4T R36.5.2) punya bug dikonfirmasi lewat
strace: openat ke /sys/kernel/debug/clock/emc/possible_rates -> ENOENT
(path lama, sudah tidak ada lagi di clock framework kernel baru) yang bikin
Argus SEGV tiap ada klien connect -- termasuk ZED SDK (pyzed), yang secara
internal tetap mencoba Argus walau device sudah dipilih via serial number,
jadi bug ini TIDAK bisa dihindari dari sisi kode kita selama masih memakai
ZED SDK. Bug di paket NVIDIA nvidia-l4t-camera 36.5.2 itu sendiri (mungkin
juga nvidia-l4t-kernel), BUKAN hardware/ZED SDK (dicoba reboot + ganti power
mode, sama saja; downgrade paket nvidia-l4t-camera dicoba lewat apt
--simulate read-only dan dibatalkan: rantai dependensi exact-version
menarik nvidia-l4t-multimedia + -utils + nvidia-l4t-nvsci, berpotensi CUDA
juga, dinilai terlalu berisiko untuk robot produksi).

ZED 2i tetap device UVC standar (YUYV side-by-side kiri+kanan di
/dev/video0), jadi tetap bisa diambil via V4L2 biasa, melewati Argus
sepenuhnya -- lihat mrm1_perception/zed_v4l2_stereo_publisher.py dan
mrm1_algorithms/zed_stereo_calib.py (parsing kalibrasi pabrik ZED +
matematika rotasi/depth, keduanya unit-tested). zed2i_rgbd_publisher (ZED
SDK) masih ada di kode untuk kembali ke depth/stereo penuh SDK bila bug
Argus di atas suatu saat diperbaiki NVIDIA -- lihat argumen launch
`camera_backend`.

PERINGATAN AKURASI: rektifikasi/depth manual zed_v4l2_stereo_publisher
BELUM divalidasi di kamera nyata (baris epipolar lurus, jarak depth sesuai
jarak terukur) -- lihat peringatan di zed_stereo_calib.py. Jangan dipakai
mengarahkan gerakan lengan nyata sebelum validasi itu (gerbang 3).

Deteksi objek/YOLO/DBL-GNG BELUM diimplementasikan di rebuild ini -- lihat
README mrm1_dashboard untuk scope.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)

    web_video = Node(
        package='web_video_server', executable='web_video_server',
        name='web_video_server',
        parameters=[{'port': 8080, 'address': '0.0.0.0', 'default_stream_type': 'mjpeg'}],
        output='screen',
    )

    if mode == 'real':
        backend = LaunchConfiguration('camera_backend').perform(context)
        if backend == 'v4l2':
            # V4L2 mentah + rektifikasi stereo manual, melewati Argus (lihat
            # docstring modul ini). Default sejak bug Argus dikonfirmasi.
            zed_camera = Node(
                package='mrm1_perception', executable='zed_v4l2_stereo_publisher',
                name='usb_cam_zed2i', output='screen',
                parameters=[{
                    'resolution': 'HD',
                    'camera_fps': 15,
                }],
            )
        elif backend == 'sdk':
            # ZED SDK langsung -- SEGV di Argus tiap klien connect pada
            # Jetson ini sampai bug NVIDIA di atas diperbaiki/didowngrade
            # dengan aman. Disimpan untuk kembali ke depth/stereo penuh SDK.
            zed_camera = Node(
                package='mrm1_perception', executable='zed2i_rgbd_publisher',
                name='usb_cam_zed2i', output='screen',
                parameters=[{
                    'resolution': 'HD2K',
                    'camera_fps': 15,
                    'depth_mode': 'PERFORMANCE',
                }],
            )
        else:
            raise ValueError(f"camera_backend '{backend}' tidak dikenal (pilihan: v4l2, sdk).")
        return [web_video, zed_camera]

    fake_camera = Node(
        package='mrm1_perception', executable='fake_camera_pub',
        name='fake_camera_pub', output='screen',
    )
    return [web_video, fake_camera]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='simulasi',
            description="'simulasi' (pola warna sintetis) atau 'real' (ZED 2i)"),
        DeclareLaunchArgument(
            'camera_backend', default_value='v4l2',
            description="mode=real saja: 'v4l2' (V4L2 + rektifikasi manual, "
                         "lewati bug Argus) atau 'sdk' (ZED SDK asli, SEGV di "
                         "Jetson ini sampai bug Argus diperbaiki/didowngrade)"),
        OpaqueFunction(function=_launch_setup),
    ])

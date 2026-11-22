"""Launch mobile base saja (tanpa arm/perception) -- berguna untuk tes isolasi.

  ros2 launch mrm1_mobile mobile.launch.py mode:=simulasi
  ros2 launch mrm1_mobile mobile.launch.py mode:=real

mode=simulasi: odom_bridge_node (baca /wheel_velocities) + fake_motor_plant
(merespons /cmd_vel, publish /wheel_velocities) + fake_scan_pub, supaya
Nav2 bisa dites tanpa hardware (lihat mrm1_arm/arm_sim_bridge.py utk pola
yang sama di lengan).

mode=real: mega_mdds10_bridge -- bridge asli Arduino Mega + Cytron MDDS10 +
encoder PG36 (lihat mrm1_firmware/mobile/mdds10_pg36_ros.ino utk firmware-nya).
Node ini baca /cmd_vel langsung dan publish /odom + TF sendiri (sudah include
integrasi odometri terkalibrasi dari encoder, TIDAK lewat /wheel_velocities
atau odom_bridge_node -- itu jalur khusus simulasi/driver generik).
/scan pada mode=real datang dari package lakibeam1 (lidar network, LakiBeam1,
default sensorip=192.168.198.2) -- di-include langsung di sini (BUKAN cuma
rencana/TODO lagi; sebelumnya ditulis "dilaunch terpisah lihat mrm1_bringup"
tapi nyatanya belum pernah benar-benar di-wire ke manapun, jadi mapping/Nav2
mode=real jalan TANPA /scan sama sekali -- slam_toolbox nunggu scan yang
tidak pernah datang, /map tidak pernah terbentuk. Ketahuan dari laporan user:
RViz dashboard "Menunggu data peta" terus padahal mapping sudah "aktif".
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_mobile = get_package_share_directory('mrm1_mobile')
    odom_bridge_params = os.path.join(pkg_mobile, 'config', 'odom_bridge.yaml')

    mode = LaunchConfiguration('mode')
    is_simulasi = IfCondition(PythonExpression(["'", mode, "' == 'simulasi'"]))
    is_real = IfCondition(PythonExpression(["'", mode, "' == 'real'"]))

    odom_bridge = Node(
        package='mrm1_mobile',
        executable='odom_bridge_node',
        name='odom_bridge_node',
        output='screen',
        parameters=[odom_bridge_params],
        condition=is_simulasi,
    )

    fake_motor_plant = Node(
        package='mrm1_mobile',
        executable='fake_motor_plant',
        name='fake_motor_plant',
        output='screen',
        parameters=[{'wheel_separation': 0.31}],
        condition=is_simulasi,
    )

    fake_scan_pub = Node(
        package='mrm1_mobile',
        executable='fake_scan_pub',
        name='fake_scan_pub',
        output='screen',
        condition=is_simulasi,
    )

    mega_mdds10_bridge = Node(
        package='mrm1_mobile',
        executable='mega_mdds10_bridge',
        name='mega_mdds10_bridge',
        output='screen',
        # DIKALIBRASI 2026-10-12 (1): linear_scale dibalik (-240.0, default
        # kode +240.0) -- hasil tes teleop fisik langsung: perintah maju malah
        # membuat robot mundur, padahal belok kiri/kanan sudah benar arahnya.
        # Ini soal PWM motor (gerakan fisik), bukan encoder.
        #
        # DIKALIBRASI 2026-10-12 (2): right_encoder_sign dibalik (-1, default
        # kode +1) -- setelah fix (1), robot fisik sudah benar untuk semua
        # arah, TAPI odom/RViz dashboard masih salah: perintah maju murni
        # (cmd_vel linear=0.2, angular=0.0) menghasilkan odom linear~=0,
        # angular~=+0.3 rad/s (robot "dianggap" diam tapi berputar). Dibukti-
        # kan lewat logging mentah tick encoder: d_left & d_right berlawanan
        # tanda padahal robot jalan lurus murni -- encoder kanan mirror-
        # mounted terhadap kiri, belum terkompensasi. Setelah dihitung dari
        # data mentah (bukan tebakan), right_encoder_sign=-1 memperbaiki
        # KEDUA kasus (maju & belok) sekaligus secara konsisten.
        parameters=[{
            'linear_scale': -240.0,
            'right_encoder_sign': -1,
            # Keep below the firmware's absolute +/-255 PWM limit.  At
            # linear.x=1.0 this yields PWM +/-240.
            'max_pwm': 240,
        }],
        condition=is_real,
    )

    lakibeam1_scan = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('lakibeam1'), 'launch', 'lakibeam1_scan.launch.py')),
        condition=is_real,
    )

    # TODO: tambahkan node scan filter, dll di sini.
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='simulasi',
            description="'simulasi' (fake_motor_plant + fake_scan_pub) atau 'real' (hardware asli)"),
        odom_bridge,
        fake_motor_plant,
        fake_scan_pub,
        mega_mdds10_bridge,
        lakibeam1_scan,
    ])

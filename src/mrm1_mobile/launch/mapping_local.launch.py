"""Mapping (SLAM) Jetson-native -- robot_state_publisher + slam_toolbox only.

  ros2 launch mrm1_mobile mapping_local.launch.py

Dipakai di Jetson, BUKAN laptop. Berbeda dari `mapping.launch.py` (yang
mem-include `mobile.launch.py`, dibuat untuk laptop + TCP relay), launch ini
TIDAK menjalankan ulang driver mobile/LiDAR karena `mrm1-mobile-sensors.service`
sudah aktif sebagai systemd unit di Jetson -- menyalakannya lagi akan
menggandakan /odom, /scan, dan TF dinamis dari mega_mdds10_bridge.

Satu-satunya tambahan di sini: robot_state_publisher (perlu untuk TF statis
base_footprint->laser, yang saat ini TIDAK diterbitkan node manapun di
Jetson) + slam_toolbox async. Lengan (arm.launch.py) berjalan terpisah lewat
unit sistem lain dan tidak disentuh launch ini.

Peta hasil dapat disimpan lewat `ros2 run nav2_map_server map_saver_cli`
(lihat mapping.launch.py untuk pola yang sama) -- TIDAK otomatis di sini,
operator harus menjalankannya secara eksplisit setelah area selesai dipetakan.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('mrm1_description')
    pkg_mobile = get_package_share_directory('mrm1_mobile')

    urdf_file = os.path.join(pkg_description, 'urdf', 'mrm1.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)
    slam_params = os.path.join(pkg_mobile, 'config', 'slam_toolbox_params.yaml')

    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        # joint_state_stamper (unit arm Jetson) sudah jalan dan menerbitkan
        # /joint_states_stamped dengan lift_joint/camera_pan_joint/
        # camera_tilt_joint yang tidak ada di /joint_states firmware mentah --
        # tanpa remap ini TF kamera/lift tidak terbentuk (lihat audit 2026-10-31).
        remappings=[('joint_states', 'joint_states_stamped')],
    )

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
        parameters=[slam_params, {'use_sim_time': False}],
    )

    return LaunchDescription([
        robot_state_pub,
        slam,
    ])

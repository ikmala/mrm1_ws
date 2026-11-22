"""
Launch: IK + target kamera lengan MRM1 ASLI, berdiri sendiri di JETSON (edge role).

Berbeda dari arm_ik_real.launch.py (LAPTOP, lewat TCP bridge /remote_*): launch ini
co-located dengan driver arm Jetson (mrm1-arm-driver.service, mode=real) dan kamera
(zed_v4l2_stereo_publisher) -- semua topik lokal, gateway lokal (127.0.0.1:9091).

TIDAK terikat ke siklus hidup mapping_local.launch.py: robot_state_publisher di sini
berdiri sendiri (sama seperti di mapping_local.launch.py, remap joint_states ->
joint_states_stamped supaya lift_joint/camera_pan_joint/camera_tilt_joint ada --
lihat audit 2026-10-31 di sana) sehingga TF kamera->mast_link terbentuk tanpa harus
mapping aktif dulu. Menjalankan robot_state_publisher DUA KALI (di sini + di
mapping_local.launch.py) pada saat bersamaan tidak masalah -- keduanya menerbitkan
TF statis identik dari URDF yang sama; cukup jalankan salah satu saja kalau mapping
sudah aktif, tidak perlu menghentikan yang lain.

Prasyarat (Jetson): mrm1-arm-driver.service aktif (micro-ROS + joint_state_stamper +
/joint_states_stamped), mrm1-web-gateway.service aktif (gateway lokal :9091 untuk
execute=gateway), mrm1-mobile-sensors.service aktif (/odom untuk reposisi platform),
zed_v4l2_stereo_publisher berjalan (RGB-D untuk camera_target).

  ros2 launch mrm1_arm arm_ik_edge.launch.py                    # hitung saja, execute=none
  ros2 launch mrm1_arm arm_ik_edge.launch.py execute:=gateway   # gerakkan lengan asli (Gerbang 3!)
  ros2 service call /arm/send_camera_target std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('mrm1_description')
    urdf_file = os.path.join(pkg_description, 'urdf', 'mrm1.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    execute = LaunchConfiguration('execute')
    reposition = LaunchConfiguration('reposition')

    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        # Sama seperti mapping_local.launch.py: /joint_states firmware mentah tidak
        # punya lift_joint/camera_pan_joint/camera_tilt_joint, jadi TF kamera/lift
        # tidak terbentuk tanpa remap ini.
        remappings=[('joint_states', 'joint_states_stamped')],
    )

    camera_target = Node(
        package='mrm1_arm', executable='camera_target', name='camera_target', output='screen',
    )

    arm_ik_node = Node(
        package='mrm1_arm', executable='arm_ik_node', name='arm_ik_node', output='screen',
        parameters=[{'params_set': 'real', 'execute': execute,
                     # Default role-aware camera_target.py/arm_ik_node.py sudah benar
                     # untuk edge (joint_states_stamped, /odom, /lift/steps lokal) --
                     # tidak perlu ditimpa di sini seperti arm_ik_real.launch.py (LAPTOP).
                     'hold_s': 5.0,
                     'reposition': reposition}],
    )

    return LaunchDescription([
        # Jetson (unit systemd) sudah mengeset ROS_DOMAIN_ID=0 di environment service;
        # default di sini mengikuti rencana migrasi (gerbang 3): domain 0,
        # rmw_fastrtps_cpp, TANPA CycloneDDS di Jetson -- override lewat
        # MRM1_ROS_DOMAIN_ID/MRM1_RMW_IMPLEMENTATION bila operator menjalankan manual
        # dari shell yang berbeda.
        SetEnvironmentVariable('ROS_DOMAIN_ID',
                               EnvironmentVariable('MRM1_ROS_DOMAIN_ID', default_value='0')),
        SetEnvironmentVariable('RMW_IMPLEMENTATION',
                               EnvironmentVariable('MRM1_RMW_IMPLEMENTATION', default_value='rmw_fastrtps_cpp')),
        SetEnvironmentVariable('MRM1_DEPLOYMENT_ROLE',
                               EnvironmentVariable('MRM1_DEPLOYMENT_ROLE', default_value='edge')),
        DeclareLaunchArgument('execute', default_value='none',
                              description="'none' (hitung saja, AMAN -- default) | 'gateway' "
                                          '(gerakkan lengan asli via gateway lokal -- Gerbang 3!)'),
        DeclareLaunchArgument('reposition', default_value='false',
                              description='reposisi platform otomatis bila p di luar jangkauan kerja '
                                          '(butuh teleop base diaktifkan; default OFF di edge)'),
        robot_state_pub,
        camera_target,
        arm_ik_node,
    ])

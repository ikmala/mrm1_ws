"""Mapping (SLAM) MRM1 -- online async SLAM Toolbox.

  ros2 launch mrm1_mobile mapping.launch.py mode:=simulasi
  ros2 launch mrm1_mobile mapping.launch.py mode:=real

Satu robot_state_publisher (perlu untuk TF base_footprint->laser) + odom
bridge (+fake sensor kalau simulasi, lewat mobile.launch.py) + slam_toolbox
async. Hasil peta di-subscribe gateway dashboard (/map), disimpan lewat
`ros2 run nav2_map_server map_saver_cli` saat operator klik "Simpan peta".
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('mrm1_description')
    pkg_mobile = get_package_share_directory('mrm1_mobile')

    urdf_file = os.path.join(pkg_description, 'urdf', 'mrm1.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)
    slam_params = os.path.join(pkg_mobile, 'config', 'slam_toolbox_params.yaml')

    mode = LaunchConfiguration('mode')

    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
    )

    mobile_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_mobile, 'launch', 'mobile.launch.py')),
        launch_arguments={'mode': mode}.items(),
    )

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
        parameters=[slam_params, {'use_sim_time': False}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='simulasi',
            description="'simulasi' (fake sensor) atau 'real'"),
        robot_state_pub,
        mobile_launch,
        slam,
    ])

"""Tes closed-loop PENUH: AMCL + controller/planner/bt_navigator Nav2 asli,
digerakkan oleh fake_motor_plant (merespons /cmd_vel) + odom_bridge_node ASLI.
Tujuan: pastikan goal 1m maju benar-benar membuat /odom berubah ~1m, bukan
cuma "diterima" doang.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    pkg_mobile = get_package_share_directory('mrm1_mobile')
    pkg_bringup = get_package_share_directory('mrm1_bringup')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    odom_bridge_params = os.path.join(pkg_mobile, 'config', 'odom_bridge.yaml')
    nav2_params = os.path.join(TOOLS_DIR, 'nav2_params_sim_test.yaml')
    map_path = os.path.join(pkg_bringup, 'maps', 'test_room.yaml')

    odom_bridge = Node(
        package='mrm1_mobile',
        executable='odom_bridge_node',
        name='odom_bridge_node',
        output='screen',
        parameters=[odom_bridge_params],
    )

    fake_motor = ExecuteProcess(
        cmd=['python3', os.path.join(TOOLS_DIR, 'fake_motor_plant.py'),
             '--ros-args', '-p', 'wheel_separation:=0.31'],
        name='fake_motor_plant', output='screen',
    )

    fake_scan = ExecuteProcess(
        cmd=['python3', os.path.join(TOOLS_DIR, 'fake_scan_pub.py')],
        name='fake_scan_pub', output='screen',
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_path,
            'use_sim_time': 'false',
            'params_file': nav2_params,
            'use_composition': 'False',
        }.items(),
    )

    return LaunchDescription([
        odom_bridge,
        fake_motor,
        fake_scan,
        nav2_bringup,
    ])

"""Localization-only stack for an MRM1 whose sensors arrive through TCP.

It runs only map_server, AMCL, and their lifecycle manager on the laptop.
No Nav2 planner, controller, or velocity publisher is launched, so this is
the lightweight and safe base for fusing RGB-D frames into a global map.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context, *args, **kwargs):
    package = get_package_share_directory('mrm1_mobile')
    source = os.path.join(package, 'config', 'nav2_params.yaml')
    with open(source, encoding='utf-8') as stream:
        params = yaml.safe_load(stream)

    params['map_server']['ros__parameters']['yaml_filename'] = \
        LaunchConfiguration('map').perform(context)
    params['amcl']['ros__parameters']['scan_topic'] = '/remote/scan'
    params['amcl']['ros__parameters']['set_initial_pose'] = True
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(LaunchConfiguration('initial_x').perform(context)),
        'y': float(LaunchConfiguration('initial_y').perform(context)),
        'z': 0.0,
        'yaw': float(LaunchConfiguration('initial_yaw').perform(context)),
    }

    handle, active = tempfile.mkstemp(prefix='mrm1_remote_localization_', suffix='.yaml')
    os.close(handle)
    with open(active, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(params, stream)

    return [
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen', parameters=[active]),
        Node(
            package='nav2_amcl', executable='amcl', name='amcl', output='screen',
            parameters=[active]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen', parameters=[active]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path of a saved 2D map YAML.'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        OpaqueFunction(function=_launch),
    ])

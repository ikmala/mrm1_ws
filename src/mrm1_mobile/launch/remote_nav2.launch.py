"""Laptop-only Nav2 for telemetry received from a remote MRM1.

This launch uses /remote/scan and /remote/odom produced by the TCP receiver.
It deliberately has no sender for ``/cmd_vel`` to the Jetson.  Nav2 can be
used to validate localisation, costmaps and plans over Tailscale, but cannot
move the physical robot until a separately reviewed command-safety channel is
implemented.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription


def _launch(context, *args, **kwargs):
    package = get_package_share_directory('mrm1_mobile')
    nav2 = get_package_share_directory('nav2_bringup')
    source = os.path.join(package, 'config', 'nav2_params.yaml')
    with open(source, encoding='utf-8') as stream:
        params = yaml.safe_load(stream)

    params['amcl']['ros__parameters']['scan_topic'] = '/remote/scan'
    params['amcl']['ros__parameters']['set_initial_pose'] = True
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(LaunchConfiguration('initial_x').perform(context)),
        'y': float(LaunchConfiguration('initial_y').perform(context)),
        'z': 0.0,
        'yaw': float(LaunchConfiguration('initial_yaw').perform(context)),
    }
    for costmap in ('local_costmap', 'global_costmap'):
        params[costmap][costmap]['ros__parameters']['obstacle_layer' if costmap == 'global_costmap' else 'voxel_layer']['scan']['topic'] = '/remote/scan'
    params['bt_navigator']['ros__parameters']['odom_topic'] = '/remote/odom'
    params['velocity_smoother']['ros__parameters']['odom_topic'] = '/remote/odom'
    # CATATAN 2026-10-16: parameter cmd_vel_topic/cmd_vel_in_topic di bawah
    # TIDAK berpengaruh di Humble -- navigation_launch.py me-remap tetap
    # cmd_vel -> cmd_vel_nav -> /cmd_vel. Output Nav2 tetap di /cmd_vel
    # laptop; keamanannya kini dari isolasi DDS Jetson (ROS_LOCALHOST_ONLY=1)
    # + web_gateway yang meneruskan /cmd_vel lewat kanal TCP hanya bila
    # operator ARM. Dibiarkan agar tidak mengubah perilaku lain.
    params['controller_server']['ros__parameters']['cmd_vel_topic'] = '/local_only/nav2_cmd_vel'
    params['velocity_smoother']['ros__parameters']['cmd_vel_in_topic'] = '/local_only/nav2_cmd_vel'
    params['velocity_smoother']['ros__parameters']['cmd_vel_out_topic'] = '/local_only/nav2_cmd_vel_smoothed'

    # Samakan batas Nav2 dengan clamp teleop_tcp_client Jetson (0.25 m/s,
    # 0.8 rad/s). Kalau Nav2 merencanakan 0.6 m/s tapi robot dipotong di
    # 0.25, DWB salah memprediksi lintasan.
    # Near the goal, aligning yaw is real progress even with zero translation.
    # The generic checker required 0.5 m / 10 s and repeatedly aborted this phase.
    controller = params['controller_server']['ros__parameters']
    controller['progress_checker'].update({
        'plugin': 'nav2_controller::PoseProgressChecker',
        'required_movement_radius': 0.05,
        'required_movement_angle': 0.10,
        'movement_time_allowance': 20.0,
    })
    follow = params['controller_server']['ros__parameters']['FollowPath']
    follow['max_vel_x'] = follow['max_speed_xy'] = 0.25
    follow['max_vel_theta'] = 0.8
    # Measured 2026-10-29: -0.21 rad/s produced no encoder change in 12 s;
    # -0.40 rad/s produced a controlled -7.14 deg turn. Reject stalled crawl
    # trajectories in DWB rather than amplifying commands after planning.
    # Both minima are required by DWB's combined speed validity check.
    follow['min_speed_xy'] = 0.02
    follow['min_speed_theta'] = 0.40
    smoother = params['velocity_smoother']['ros__parameters']
    smoother['max_velocity'] = [0.25, 0.0, 0.8]
    smoother['min_velocity'] = [-0.25, 0.0, -0.8]

    handle, active = tempfile.mkstemp(prefix='mrm1_remote_nav2_', suffix='.yaml')
    os.close(handle)
    with open(active, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(params, stream)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map').perform(context),
            'params_file': active,
            'use_sim_time': 'false',
            'use_composition': 'False',
        }.items(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path of a saved 2D map YAML.'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        OpaqueFunction(function=_launch),
    ])

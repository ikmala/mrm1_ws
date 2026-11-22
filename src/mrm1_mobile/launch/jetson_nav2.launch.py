"""Nav2 SANDBOX di Jetson (rancangan opsi 2, tahap P1): lokalisasi, costmap, dan rencana TANPA menggerakkan robot.

Berjalan di domain ROS terpisah (bawaan 2) dan menerima /scan, /odom, /tf dari domain robot (0) lewat `domain_relay` SATU ARAH.
Karena domain berbeda, Nav2 tidak punya jalur apa pun ke /cmd_vel driver motor.  Menggerakkan robot (P2) akan memakai saluran
perintah terpisah yang melewati penjaga ARM, bukan lewat domain ini.

    export MRM1_ROS_DOMAIN_ID=2; source ~/mrm1_ws_auto/ros_auto.sh
    ros2 launch mrm1_mobile jetson_nav2.launch.py map:=/home/mrm1/mrm1_ws/maps/peta_Greenhouse.yaml initial_x:=0 initial_y:=0 initial_yaw:=0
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
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch(context, *args, **kwargs):
    package = get_package_share_directory('mrm1_mobile')
    nav2 = get_package_share_directory('nav2_bringup')
    source = os.path.join(package, 'config', 'nav2_params.yaml')
    with open(source, encoding='utf-8') as stream:
        params = yaml.safe_load(stream)

    params['amcl']['ros__parameters']['scan_topic'] = '/scan'
    params['amcl']['ros__parameters']['set_initial_pose'] = True
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(LaunchConfiguration('initial_x').perform(context)),
        'y': float(LaunchConfiguration('initial_y').perform(context)),
        'z': 0.0,
        'yaw': float(LaunchConfiguration('initial_yaw').perform(context)),
    }
    for costmap in ('local_costmap', 'global_costmap'):
        params[costmap][costmap]['ros__parameters']['obstacle_layer' if costmap == 'global_costmap' else 'voxel_layer']['scan']['topic'] = '/scan'
    params['bt_navigator']['ros__parameters']['odom_topic'] = '/odom'
    params['velocity_smoother']['ros__parameters']['odom_topic'] = '/odom'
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

    description = get_package_share_directory('mrm1_description')
    urdf = os.path.join(description, 'urdf', 'mrm1.urdf.xacro')
    relay = Node(package='mrm1_mobile', executable='domain_relay', name='domain_relay', output='screen',
                 arguments=['--ros-args', '-p', 'src_domain:=' + LaunchConfiguration('src_domain').perform(context),
                            '-p', 'dst_domain:=' + os.environ.get('ROS_DOMAIN_ID', '2')])
    # Relay perintah Nav2 (domain sandbox -> domain robot, SATU topik, hanya ke /cmd_vel_nav_out milik penjaga). BAWAAN MATI:
    # jalur perintah ke robot hanya dinyalakan dengan cmd_relay:=true (docs/saluran_perintah_terjaga.md).
    extra = []
    if LaunchConfiguration('cmd_relay').perform(context).lower() == 'true':
        extra.append(Node(package='mrm1_mobile', executable='cmd_relay', name='cmd_relay', output='screen',
                          arguments=['--ros-args', '-p', 'src_domain:=' + os.environ.get('ROS_DOMAIN_ID', '2'),
                                     '-p', 'dst_domain:=' + LaunchConfiguration('src_domain').perform(context)]))
    # Pose AMCL (data saja) ke domain robot untuk penjaga dan perekam; selalu menyala karena tidak membawa perintah apa pun.
    pose_relay = Node(package='mrm1_mobile', executable='state_relay', name='state_relay', output='screen',
                      arguments=['--ros-args', '-p', 'src_domain:=' + os.environ.get('ROS_DOMAIN_ID', '2'),
                                 '-p', 'dst_domain:=' + LaunchConfiguration('src_domain').perform(context)])
    # Pembatalan goal (domain robot -> sandbox): SELALU menyala, karena sinyal keselamatan dari penjaga harus sampai ke Nav2.
    cancel_relay = Node(package='mrm1_mobile', executable='cancel_relay', name='cancel_relay', output='screen',
                        arguments=['--ros-args', '-p', 'src_domain:=' + LaunchConfiguration('src_domain').perform(context),
                                   '-p', 'dst_domain:=' + os.environ.get('ROS_DOMAIN_ID', '2')])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf]), value_type=str)}])
    return [relay, pose_relay, cancel_relay, *extra, rsp, IncludeLaunchDescription(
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
        DeclareLaunchArgument('src_domain', default_value='0', description='domain ROS robot (sumber sensor)'),
        DeclareLaunchArgument('cmd_relay', default_value='false',
                              description='true = nyalakan relay perintah Nav2 ke penjaga (domain robot); bawaan mati'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        OpaqueFunction(function=_launch),
    ])

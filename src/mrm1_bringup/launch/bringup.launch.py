"""Integrasi robot MRM1: description (satu robot_state_publisher) + mobile
(odom + Nav2) + arm (opsional) + perception (opsional).

  ros2 launch mrm1_bringup bringup.launch.py mode:=simulasi
  ros2 launch mrm1_bringup bringup.launch.py mode:=real map:=/path/ke/map.yaml
  ros2 launch mrm1_bringup bringup.launch.py mode:=simulasi with_arm:=false

mode=simulasi: fake_motor_plant + fake_scan_pub (mrm1_mobile) + arm_sim_bridge
(mrm1_arm) menggantikan hardware.
`map` WAJIB diisi untuk mode=real (map test_room cuma untuk simulasi).

with_arm/with_perception (default true): matikan kalau cuma mau mobile+Nav2
sendirian -- mobile/arm/perception memang TIDAK saling depend (lihat README
root workspace), jadi gateway dashboard bisa start Nav2 tanpa ikut
menyalakan servis arm (dua service yang independen di UI dashboard).

initial_x/initial_y/initial_yaw: AMCL di-set_initial_pose dengan nilai ini
setiap kali bringup ini di-(re)start (default 0,0,0). Ini BUKAN publish
/initialpose ke AMCL yang sudah jalan -- pelajaran dari investigasi freeze
sebelumnya: publish /initialpose live ke AMCL yang sudah aktif pernah
terbukti membuat particle filter macet permanen. Satu-satunya cara yang
konsisten berhasil adalah set initial_pose di parameter AMCL SAAT START,
jadi kalau mau ganti posisi awal robot asli, restart bringup ini dengan
initial_x/y/yaw baru (persis yang dilakukan dashboard lewat /api/initialpose).

mobile/arm/perception sengaja TIDAK saling depend satu sama lain (lihat
README root workspace) -- package ini satu-satunya yang "tahu semua".
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _make_nav2_params_file(context):
    """Copy nav2_params.yaml mrm1_mobile + set_initial_pose (initial_x/y/yaw)
    supaya AMCL langsung tahu posisi awal begitu start, tanpa publish
    /initialpose live (lihat catatan di docstring atas modul ini)."""
    src = os.path.join(
        get_package_share_directory('mrm1_mobile'), 'config', 'nav2_params.yaml')

    x = float(LaunchConfiguration('initial_x').perform(context))
    y = float(LaunchConfiguration('initial_y').perform(context))
    yaw = float(LaunchConfiguration('initial_yaw').perform(context))

    with open(src) as f:
        params = yaml.safe_load(f)
    params['amcl']['ros__parameters']['set_initial_pose'] = True
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': x, 'y': y, 'z': 0.0, 'yaw': yaw,
    }
    dst = '/tmp/mrm1_bringup_nav2_params_active.yaml'
    with open(dst, 'w') as f:
        yaml.safe_dump(params, f)
    return dst


def _launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)

    pkg_description = get_package_share_directory('mrm1_description')
    pkg_bringup = get_package_share_directory('mrm1_bringup')
    pkg_mobile = get_package_share_directory('mrm1_mobile')
    pkg_arm = get_package_share_directory('mrm1_arm')
    pkg_perception = get_package_share_directory('mrm1_perception')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    urdf_file = os.path.join(pkg_description, 'urdf', 'mrm1.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    map_arg = LaunchConfiguration('map').perform(context)
    if not map_arg:
        map_arg = os.path.join(pkg_bringup, 'maps', 'test_room.yaml')

    nav2_params = _make_nav2_params_file(context)

    # ===== Satu robot_state_publisher untuk SELURUH robot =====
    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
    )

    # ===== Mobile: odom bridge (+ fake sensor kalau simulasi) =====
    mobile_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_mobile, 'launch', 'mobile.launch.py')),
        launch_arguments={'mode': mode}.items(),
    )

    # ===== Nav2 (localization + navigation) =====
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_arg,
            'use_sim_time': 'false',
            'params_file': nav2_params,
            'use_composition': 'False',
        }.items(),
    )

    # ===== Arm (opsional, rsp dimatikan -- sudah disediakan di atas) =====
    with_arm = LaunchConfiguration('with_arm')
    arm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_arm, 'launch', 'arm.launch.py')),
        launch_arguments={'mode': mode, 'with_rsp': 'false'}.items(),
        condition=IfCondition(PythonExpression(["'", with_arm, "' == 'true'"])),
    )

    # ===== Perception (opsional, masih stub) =====
    with_perception = LaunchConfiguration('with_perception')
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_perception, 'launch', 'perception.launch.py')),
        condition=IfCondition(PythonExpression(["'", with_perception, "' == 'true'"])),
    )

    return [robot_state_pub, mobile_launch, nav2_launch, arm_launch, perception_launch]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='simulasi',
            description="'simulasi' (fake sensor, tanpa hardware) atau 'real'"),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Path ke map .yaml. Kosong = pakai maps/test_room.yaml (simulasi saja).'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('with_arm', default_value='true'),
        DeclareLaunchArgument('with_perception', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])

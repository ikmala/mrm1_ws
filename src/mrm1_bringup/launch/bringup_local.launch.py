"""Nav2 Jetson-native -- localization + navigation saja, TANPA menyalakan
ulang driver mobile/arm.

  ros2 launch mrm1_bringup bringup_local.launch.py map:=/path/ke/map.yaml

Dipakai di Jetson, BUKAN laptop. Berbeda dari `bringup.launch.py` (yang
mem-include `mobile.launch.py` dan, default, `arm.launch.py` -- dibuat untuk
laptop/simulasi di mana driver belum berjalan), launch ini TIDAK menyalakan
ulang mega_mdds10_bridge (sudah always-on lewat mrm1-mobile-sensors.service)
maupun OpenRB arm driver (mrm1-arm-driver.service) -- menyalakannya lagi akan
menggandakan /odom, /scan, TF dinamis, dan port serial yang sama (lihat
mapping_local.launch.py untuk pola serupa yang sudah dipakai mapping).

KESELAMATAN GERAK (task #56 lanjutan): Nav2 bawaan (nav2_bringup) mem-remap
output velocity_smoother ke `/cmd_vel` langsung -- itu akan membuat Nav2
menggerakkan motor TANPA melalui EdgeCommandGuard sama sekali (beda dengan
/api/cmd_vel yang sudah di-ARM/token). Di sini output Nav2 di-remap ke
`/cmd_vel_nav_out` (bukan `/cmd_vel`); web_gateway men-subscribe topic itu
dan meneruskannya lewat `publish_cmd()` -- fungsi guard yang SAMA dipakai
teleop manual -- sehingga Nav2 baru benar-benar menggerakkan robot setelah
operator meng-ARM kanal "command", persis seperti teleop manual.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def _make_nav2_params_file(context):
    """Sama seperti bringup.launch.py: set_initial_pose dari initial_x/y/yaw
    di parameter AMCL saat start (bukan publish /initialpose live -- lihat
    catatan di bringup.launch.py kenapa itu pernah membuat AMCL freeze)."""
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
    dst = '/tmp/mrm1_bringup_local_nav2_params_active.yaml'
    with open(dst, 'w') as f:
        yaml.safe_dump(params, f)
    return dst


def _launch_setup(context, *args, **kwargs):
    pkg_description = get_package_share_directory('mrm1_description')
    pkg_bringup = get_package_share_directory('mrm1_bringup')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    urdf_file = os.path.join(pkg_description, 'urdf', 'mrm1.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    map_arg = LaunchConfiguration('map').perform(context)
    if not map_arg:
        map_arg = os.path.join(pkg_bringup, 'maps', 'test_room.yaml')

    nav2_params = _make_nav2_params_file(context)

    # robot_state_publisher sendiri -- joint_state_stamper (unit arm Jetson)
    # sudah jalan dan menerbitkan /joint_states_stamped dengan
    # lift_joint/camera_pan_joint/camera_tilt_joint (lihat catatan yang sama
    # di mapping_local.launch.py, DIAUDIT 2026-10-31).
    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        remappings=[('joint_states', 'joint_states_stamped')],
    )

    # SetRemap dievaluasi SEBELUM remap bawaan navigation_launch.py
    # (cmd_vel->cmd_vel_nav->cmd_vel_smoothed->cmd_vel) karena remap yang
    # didaftar lebih dulu di command line rclcpp menang -- diverifikasi
    # langsung (bukan ditebak): "ros2 run ... --ros-args -r cmd_vel:=A
    # -r cmd_vel:=B" selalu me-resolve ke A, remap pertama yang match.
    # Dibungkus GroupAction(scoped=True) supaya remap ini TIDAK ikut
    # terpasang pada robot_state_pub (yang tidak butuh) atau bocor ke actions
    # lain di luar grup ini.
    nav2_group = GroupAction([
        SetRemap(src='cmd_vel', dst='cmd_vel_nav_out'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': map_arg,
                'use_sim_time': 'false',
                'params_file': nav2_params,
                'use_composition': 'False',
            }.items(),
        ),
    ])

    return [robot_state_pub, nav2_group]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='',
            description='Path ke map .yaml. Kosong = pakai maps/test_room.yaml.'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        OpaqueFunction(function=_launch_setup),
    ])

#!/usr/bin/env python3
"""
Launch: Lengan MRM1 -- mode simulasi (ringan, tanpa Gazebo) atau real
(OpenRB-150 + micro-ROS).

  ros2 launch mrm1_arm arm.launch.py mode:=simulasi
  ros2 launch mrm1_arm arm.launch.py mode:=real serial_port:=/dev/ttyACM0
  ros2 launch mrm1_arm arm.launch.py mode:=real with_rsp:=false   # bersama mobile

Topics:
  /arm/joint_command  sensor_msgs/JointState   -> kirim target posisi
  /joint_states       sensor_msgs/JointState   <- posisi aktual arm

Contoh gerak arm:
  ros2 topic pub /arm/joint_command sensor_msgs/msg/JointState \
    "{name: ['pan_joint','shoulder_joint','elbow_joint','wrist_joint'], \
      position: [0.0, -0.8, 1.5, 0.0]}" --once

Catatan mode=simulasi: versi lama launch ini pakai Gazebo (spawn_entity +
controller_manager spawner). Diganti ke arm_sim_bridge.py (node visual
ringan, tanpa physics engine) -- pola yang sama dipakai di seluruh project
ini (lihat tools/ di root workspace), karena Gazebo pernah bermasalah di
platform robot ini. arm_bridge.py (jembatan ke ros2_control) disimpan untuk
suatu saat Gazebo physics sim penuh dicoba lagi (lihat arm_links.urdf.xacro,
tag <ros2_control> masih ada), tapi tidak dipakai mode manapun di sini.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('mrm1_description')
    urdf_file = os.path.join(pkg_description, 'urdf', 'mrm1.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    mode = LaunchConfiguration('mode')
    serial_port = LaunchConfiguration('serial_port')
    with_rsp = LaunchConfiguration('with_rsp')

    is_simulasi = IfCondition(PythonExpression(["'", mode, "' == 'simulasi'"]))
    is_simulasi_with_rsp = IfCondition(
        PythonExpression(["'", mode, "' == 'simulasi' and '", with_rsp, "' == 'true'"]))
    is_real = IfCondition(PythonExpression(["'", mode, "' == 'real'"]))
    is_real_with_rsp = IfCondition(
        PythonExpression(["'", mode, "' == 'real' and '", with_rsp, "' == 'true'"]))

    # ===== mode=simulasi: robot_state_publisher + arm_sim_bridge (ringan) =====
    # with_rsp:=false kalau dipanggil dari mrm1_bringup (yang sudah punya satu
    # robot_state_publisher sendiri utk seluruh robot -- base+arm+kamera).
    rsp_sim = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        condition=is_simulasi_with_rsp,
    )

    arm_sim_bridge = Node(
        package='mrm1_arm', executable='arm_sim_bridge',
        name='arm_sim_bridge', output='screen',
        condition=is_simulasi,
    )

    # ===== mode=real: micro-ROS agent (serial) + OpenRB-150 firmware =====
    micro_ros_agent = ExecuteProcess(
        cmd=['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent',
             'serial', '--dev', serial_port, '-b', '115200'],
        output='screen',
        condition=is_real,
    )

    joint_state_stamper = Node(
        package='mrm1_arm', executable='joint_state_stamper',
        name='joint_state_stamper', output='screen',
        condition=is_real,
    )

    rsp_real = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        remappings=[('joint_states', 'joint_states_stamped')],
        condition=is_real_with_rsp,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='simulasi',
            description="'simulasi' (ringan, tanpa Gazebo) atau 'real' (OpenRB-150 via micro-ROS)"),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyACM1',
            description='[mode=real] Serial port OpenRB-150 (cek: ls /dev/ttyACM*)'),
        DeclareLaunchArgument(
            'with_rsp', default_value='true',
            description='true=standalone arm (punya robot_state_publisher sendiri), '
                        'false=dipanggil dari mrm1_bringup (rsp sudah disediakan di sana)'),
        rsp_sim,
        arm_sim_bridge,
        micro_ros_agent,
        joint_state_stamper,
        rsp_real,
    ])

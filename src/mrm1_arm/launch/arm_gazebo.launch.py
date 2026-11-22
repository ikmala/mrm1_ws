"""
Launch: simulasi fisika lengan MRM1 di Gazebo (Subbab 3.5 proposal) + IK/FK.

Memakai Gazebo Classic 11 + gazebo_ros2_control yang terpasang di laptop
(Ignition Fortress / ros_gz belum terpasang). URDF yang sama dengan robot asli;
arm_bridge menerjemahkan /arm/joint_command (lift = arah, seperti firmware) ke
arm_position_controller, joint_state_broadcaster menerbitkan /joint_states.

  ros2 launch mrm1_arm arm_gazebo.launch.py                 # gzserver saja
  ros2 launch mrm1_arm arm_gazebo.launch.py gui:=true       # + jendela Gazebo
  ros2 topic pub --once /arm/ik_target geometry_msgs/msg/PointStamped \
    "{header: {frame_id: mast_link}, point: {x: 0.45, y: 0.05, z: 0.30}}"

Hasil: /arm/fk_status (model) dan /arm/fk_status_actual (posisi sendi hasil
fisika Gazebo), CSV ke ~/mrm1_ws/hasil/arm_fk_gazebo_*.csv.
"""
import os
import re
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_ros = get_package_share_directory('gazebo_ros')
    urdf_file = os.path.join(get_package_share_directory('mrm1_description'), 'urdf', 'mrm1.urdf.xacro')
    # gazebo_ros2_control meneruskan robot_description sebagai argumen --param dan gagal
    # mem-parse komentar XML (berisi ':=' / kutip); buang komentar & baris kosong.
    urdf = subprocess.check_output(['xacro', urdf_file], text=True)
    urdf = re.sub(r'<!--.*?-->', '', urdf, flags=re.S)
    robot_description = '\n'.join(line for line in urdf.splitlines() if line.strip())
    gui = LaunchConfiguration('gui')
    sim = {'use_sim_time': True}

    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-topic', 'robot_description', '-entity', 'mrm1'])
    broadcaster = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster'])
    arm_controller = Node(package='controller_manager', executable='spawner', output='screen',
                          arguments=['arm_position_controller'])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')), condition=IfCondition(gui)),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, **sim}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=broadcaster, on_exit=[arm_controller])),
        Node(package='mrm1_arm', executable='arm_bridge', output='screen', parameters=[sim]),
        Node(package='mrm1_arm', executable='arm_ik_node', name='arm_ik_node', output='screen',
             parameters=[{'params_set': 'real', 'execute': 'sim', **sim}]),
        Node(package='mrm1_arm', executable='arm_fk_verifier', name='arm_fk_verifier', output='screen',
             parameters=[{'params_set': 'real', 'joint_topic': '/arm/ik_solution',
                          'csv_path': '~/mrm1_ws/hasil/arm_fk_gazebo_model.csv', **sim}]),
        Node(package='mrm1_arm', executable='arm_fk_verifier', name='arm_fk_verifier_actual',
             output='screen',
             parameters=[{'params_set': 'real', 'joint_topic': '/joint_states', 'pitch_tol_deg': 1.0,
                          'csv_path': '~/mrm1_ws/hasil/arm_fk_gazebo_actual.csv', **sim}],
             remappings=[('/arm/fk_status', '/arm/fk_status_actual'),
                         ('/arm/fk_position', '/arm/fk_position_actual')]),
    ])

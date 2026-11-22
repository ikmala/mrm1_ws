"""Local-only TF tree for visualizing TCP telemetry from a remote MRM1.

This launch never creates a mobile driver, Nav2 node, teleop, or cmd_vel
publisher.  It is safe to run while the robot is stationary at another site.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description = get_package_share_directory('mrm1_description')
    xacro_file = os.path.join(description, 'urdf', 'mrm1.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    return LaunchDescription([
        # Telemetry kini membawa umpan balik lengan (/remote/arm_joint_states,
        # /remote/lift/steps, tilt kamera). Merger menyusunnya jadi joint
        # lengkap di topik privat remote_joint_states; /joint_states global
        # tetap tidak dipakai supaya simulator lokal tidak ikut menggerakkan model.
        Node(package='mrm1_arm', executable='remote_joint_state_merger',
             name='remote_joint_state_merger', output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='remote_robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
             remappings=[('joint_states', 'remote_joint_states')]),
        Node(package='mrm1_mobile', executable='remote_odom_tf_broadcaster',
             name='remote_odom_tf_broadcaster', output='screen'),
    ])

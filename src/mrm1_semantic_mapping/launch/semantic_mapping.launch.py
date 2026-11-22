from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description():
    params = os.path.join(get_package_share_directory('mrm1_semantic_mapping'),
                          'config', 'semantic_mapping.yaml')
    return LaunchDescription([
        Node(package='mrm1_semantic_mapping', executable='rgbd_zenoh_receiver',
             name='rgbd_zenoh_receiver', output='screen'),
        Node(package='mrm1_semantic_mapping', executable='semantic_graph',
             name='semantic_graph', parameters=[params], output='screen'),
    ])

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('mavlink_failsafe_bridge')
    config_file = os.path.join(pkg_dir, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='mavlink_failsafe_bridge',
            executable='bridge_node',
            name='mavlink_failsafe_bridge',
            output='screen',
            parameters=[config_file],
        ),
        Node(
            package='mavlink_failsafe_bridge',
            executable='gcs_node',
            name='mavlink_gcs_ui',
            output='screen',
        ),
    ])

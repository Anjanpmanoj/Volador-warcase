import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_dir = get_package_share_directory('tracker')
    config_file = os.path.join(config_dir, 'config', 'tracker.yaml')

    tracker_node = Node(
        package='tracker',
        executable='tracker_node',
        name='tracker_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        tracker_node
    ])

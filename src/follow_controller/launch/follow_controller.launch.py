import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_dir = get_package_share_directory('follow_controller')
    config_file = os.path.join(config_dir, 'config', 'follow_controller.yaml')

    follow_node = Node(
        package='follow_controller',
        executable='follow_controller_node',
        name='follow_controller_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        follow_node
    ])

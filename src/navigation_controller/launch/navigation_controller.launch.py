import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_dir = get_package_share_directory('navigation_controller')
    config_file = os.path.join(config_dir, 'config', 'navigation_controller.yaml')

    nav_node = Node(
        package='navigation_controller',
        executable='navigation_controller_node',
        name='navigation_controller_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        nav_node
    ])

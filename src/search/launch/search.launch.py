import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Retrieve configuration file path
    config_dir = get_package_share_directory('search')
    config_file = os.path.join(config_dir, 'config', 'search.yaml')

    search_node = Node(
        package='search',
        executable='search_node',
        name='search_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        search_node
    ])
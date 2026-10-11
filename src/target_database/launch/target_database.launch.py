from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    config = os.path.join(
        get_package_share_directory(
            'target_database'),
        'config',
        'target_database.yaml'
    )

    return LaunchDescription(
        [
            Node(
                package='target_database',
                executable='target_database_node',
                name='target_database_node',
                output='screen',
                parameters=[config]
            )
        ]
    )
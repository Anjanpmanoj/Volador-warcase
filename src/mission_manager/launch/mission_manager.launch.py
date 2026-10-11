from launch import LaunchDescription

from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    config_file = os.path.join(

        get_package_share_directory('mission_manager'),

        'config',

        'mission_manager.yaml'

    )

    return LaunchDescription(

        [

            Node(

                package='mission_manager',

                executable='mission_manager_node',

                name='mission_manager',

                output='screen',

                parameters=[

                    config_file

                ]

            )

        ]

    )

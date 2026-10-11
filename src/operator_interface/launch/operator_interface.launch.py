from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription(
        [

            Node(
                package="operator_interface",

                executable="operator_interface_node",

                name="operator_interface_node",

                output="screen",

                parameters=[
                    "config/operator_interface.yaml"
                ]
            )

        ]
    )
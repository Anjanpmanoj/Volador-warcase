import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = get_package_share_directory('detector')
    config_file = os.path.join(config_dir, 'config', 'detector.yaml')

    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera',
        description='ROS image topic consumed by detector_node'
    )

    image_topic = LaunchConfiguration('image_topic')

    detector_node = Node(
        package='detector',
        executable='detector_node',
        name='detector_node',
        output='screen',
        parameters=[
            config_file,
            {
                'image_topic': image_topic
            }
        ]
    )

    return LaunchDescription([
        image_topic_arg,
        detector_node
    ])

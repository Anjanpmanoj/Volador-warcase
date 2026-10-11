import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = get_package_share_directory('detector')
    config_file = os.path.join(config_dir, 'config', 'detector.yaml')

    camera_mode_arg = DeclareLaunchArgument(
        'camera_mode',
        default_value='mock',
        description='Camera source mode: mock, video, images, gazebo'
    )
    video_path_arg = DeclareLaunchArgument(
        'video_path',
        default_value='',
        description='Path to video file (only used in video mode)'
    )
    images_dir_arg = DeclareLaunchArgument(
        'images_dir',
        default_value='',
        description='Directory containing image sequence (only used in images mode)'
    )
    gazebo_image_topic_arg = DeclareLaunchArgument(
        'gazebo_image_topic',
        default_value='/camera/image',
        description='Topic to subscribe to for Gazebo camera frames'
    )
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera',
        description='ROS image topic published by camera_node and consumed by detector_node'
    )

    camera_mode = LaunchConfiguration('camera_mode')
    video_path = LaunchConfiguration('video_path')
    images_dir = LaunchConfiguration('images_dir')
    gazebo_image_topic = LaunchConfiguration('gazebo_image_topic')
    image_topic = LaunchConfiguration('image_topic')

    camera_node = Node(
        package='detector',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[
            config_file,
            {
                'camera_mode': camera_mode,
                'video_path': video_path,
                'images_dir': images_dir,
                'gazebo_image_topic': gazebo_image_topic
            }
        ]
    )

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
        camera_mode_arg,
        video_path_arg,
        images_dir_arg,
        gazebo_image_topic_arg,
        image_topic_arg,
        camera_node,
        detector_node
    ])

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Resolve the launch directory path relative to this script
    launch_dir = os.path.dirname(os.path.realpath(__file__))

    # Declare camera configuration arguments
    camera_mode_arg = DeclareLaunchArgument(
        'camera_mode',
        default_value='mock',
        description='Camera mode: mock, video, images, gazebo'
    )
    video_path_arg = DeclareLaunchArgument(
        'video_path',
        default_value='',
        description='Path to video file'
    )
    images_dir_arg = DeclareLaunchArgument(
        'images_dir',
        default_value='',
        description='Directory containing image sequence'
    )
    gazebo_image_topic_arg = DeclareLaunchArgument(
        'gazebo_image_topic',
        default_value='/camera/image',
        description='Topic to subscribe to for Gazebo camera frames'
    )

    # Launch Configurations
    camera_mode = LaunchConfiguration('camera_mode')
    video_path = LaunchConfiguration('video_path')
    images_dir = LaunchConfiguration('images_dir')
    gazebo_image_topic = LaunchConfiguration('gazebo_image_topic')

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'perception.launch.py')),
        launch_arguments={
            'camera_mode': camera_mode,
            'video_path': video_path,
            'images_dir': images_dir,
            'gazebo_image_topic': gazebo_image_topic
        }.items()
    )

    tracking_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'tracking.launch.py'))
    )

    mission_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'mission.launch.py'))
    )

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'control.launch.py'))
    )

    interfaces_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'interfaces.launch.py'))
    )

    return LaunchDescription([
        camera_mode_arg,
        video_path_arg,
        images_dir_arg,
        gazebo_image_topic_arg,
        perception_launch,
        tracking_launch,
        mission_launch,
        control_launch,
        interfaces_launch
    ])

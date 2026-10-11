import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    sim_dir = get_package_share_directory('simulation')
    debug_dir = get_package_share_directory('debug_interface')

    # Declare camera configurations
    camera_mode_arg = DeclareLaunchArgument(
        'camera_mode',
        default_value='gazebo',
        description='Camera mode: gazebo, mock, video, images'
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
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='battlefield.sdf',
        description='World file name or absolute path'
    )

    # Launch Configurations
    camera_mode = LaunchConfiguration('camera_mode')
    video_path = LaunchConfiguration('video_path')
    images_dir = LaunchConfiguration('images_dir')
    gazebo_image_topic = LaunchConfiguration('gazebo_image_topic')
    world = LaunchConfiguration('world')

    # 1. Launch simulation (PX4 SITL, Gazebo, Camera, MAVROS, and Autonomy Stack)
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'simulation.launch.py')
        ),
        launch_arguments={
            'model': 'x500_vision',
            'sys_autostart': '4005',
            'world': world,
            'camera_mode': camera_mode,
            'video_path': video_path,
            'images_dir': images_dir,
            'gazebo_image_topic': gazebo_image_topic
        }.items()
    )

    # 2. Launch debug interface (Debug Visualization, Robot State Publisher, Foxglove Bridge, RViz2)
    debug_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(debug_dir, 'launch', 'debug.launch.py')
        ),
        launch_arguments={
            'rviz': 'true',
            'foxglove': 'true'
        }.items()
    )

    return LaunchDescription([
        camera_mode_arg,
        video_path_arg,
        images_dir_arg,
        gazebo_image_topic_arg,
        world_arg,
        simulation_launch,
        debug_launch
    ])

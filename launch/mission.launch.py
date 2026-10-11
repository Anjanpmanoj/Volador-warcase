import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    mission_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('mission_manager'), 'launch', 'mission_manager.launch.py')
        )
    )

    search_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('search'), 'launch', 'search.launch.py')
        )
    )

    return LaunchDescription([
        mission_launch,
        search_launch
    ])

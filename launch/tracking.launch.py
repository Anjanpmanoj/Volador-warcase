import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    tracker_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('tracker'), 'launch', 'tracker.launch.py')
        )
    )

    database_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('target_database'), 'launch', 'target_database.launch.py')
        )
    )

    return LaunchDescription([
        tracker_launch,
        database_launch
    ])

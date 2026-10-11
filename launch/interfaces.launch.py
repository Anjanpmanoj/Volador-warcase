import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    px4_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('px4_interface'), 'launch', 'px4_interface.launch.py')
        )
    )

    operator_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('operator_interface'), 'launch', 'operator_interface.launch.py')
        )
    )

    return LaunchDescription([
        px4_launch,
        operator_launch
    ])

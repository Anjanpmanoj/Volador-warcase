import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Resolve package directories
    sim_dir = get_package_share_directory('simulation')
    debug_dir = get_package_share_directory('debug_interface')

    # Arguments
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true', description='Whether to start RViz2')
    foxglove_arg = DeclareLaunchArgument('foxglove', default_value='true', description='Whether to start Foxglove Bridge')
    record_arg = DeclareLaunchArgument('record', default_value='false', description='Whether to record a Rosbag of debug topics')
    bag_prefix_arg = DeclareLaunchArgument('bag_prefix', default_value='debug_session', description='Bag recording prefix name')

    # 1. Main Simulation (MAVROS SITL, Gazebo, and Autonomy stage1 stack)
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'simulation.launch.py')
        )
    )

    # 2. Debug Environment (Foxglove Bridge, RViz2, Visualizer node, and Bag Recorder)
    debug_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(debug_dir, 'launch', 'debug.launch.py')
        ),
        launch_arguments={
            'rviz': LaunchConfiguration('rviz'),
            'foxglove': LaunchConfiguration('foxglove'),
            'record': LaunchConfiguration('record'),
            'bag_prefix': LaunchConfiguration('bag_prefix')
        }.items()
    )

    return LaunchDescription([
        rviz_arg,
        foxglove_arg,
        record_arg,
        bag_prefix_arg,
        simulation_launch,
        debug_launch
    ])

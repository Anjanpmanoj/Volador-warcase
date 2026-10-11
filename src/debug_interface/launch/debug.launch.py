import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Resolve package paths
    debug_dir = get_package_share_directory('debug_interface')
    rviz_config_path = os.path.join(debug_dir, 'rviz', 'default.rviz')
    urdf_path = os.path.join(debug_dir, 'urdf', 'uav.urdf')

    # Read URDF file contents
    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    # Launch Configurations
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true', description='Whether to start RViz2')
    foxglove_arg = DeclareLaunchArgument('foxglove', default_value='true', description='Whether to start Foxglove Bridge')
    record_arg = DeclareLaunchArgument('record', default_value='false', description='Whether to record a Rosbag of debug topics')
    bag_prefix_arg = DeclareLaunchArgument('bag_prefix', default_value='debug_session', description='Bag recording prefix name')

    # 1. Debug Visualization and Diagnostics Aggregator Node
    debug_node = Node(
        package='debug_interface',
        executable='debug_visualization_node',
        name='debug_visualization_node',
        output='screen',
        parameters=[{
            'prediction_horizon': 2.0,
            'diagnostics_rate': 1.0,
            'marker_publish_rate': 10.0,
            # Operator selection panel: set to a target ID to publish a
            # SelectedTarget message on /operator/selected_target.
            # Equivalent to: ros2 param set /debug_visualization_node selected_target_id <ID>
            'selected_target_id': 0,
            'use_sim_time': True,
        }]
    )

    # 2. Robot State Publisher (publishes drone model URDF to /robot_description)
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True,
        }]
    )

    # 3. Foxglove Bridge Node (WebSocket server)
    foxglove_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('foxglove')),
        parameters=[{
            'port': 8765,
            'address': '0.0.0.0',
            'send_buffer_limit': 10000000,
            'use_compression': True
        }]
    )

    # 4. RViz2 Node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    # 5. Bag Recording Process
    record_topics = [
        '/camera/image',
        '/detector/annotated_image',
        '/targets/detections',
        '/targets/tracked',
        '/targets/history',
        '/mission/state',
        '/control/search_command',
        '/control/follow_command',
        '/vehicle/command',
        '/telemetry/state',
        '/health/detector',
        '/health/tracker',
        '/system/events',
        '/system/log',
        '/tf',
        '/tf_static',
        '/clock'
    ]
    
    bag_record_proc = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', LaunchConfiguration('bag_prefix')] + record_topics,
        output='screen',
        condition=IfCondition(LaunchConfiguration('record'))
    )

    return LaunchDescription([
        rviz_arg,
        foxglove_arg,
        record_arg,
        bag_prefix_arg,
        debug_node,
        rsp_node,
        foxglove_node,
        rviz_node,
        bag_record_proc
    ])

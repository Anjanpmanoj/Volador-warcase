import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_mock_px4 = LaunchConfiguration("use_mock_px4")

    tracker_config = os.path.join(get_package_share_directory("tracker"), "config", "tracker.yaml")
    database_config = os.path.join(get_package_share_directory("target_database"), "config", "target_database.yaml")
    mission_config = os.path.join(get_package_share_directory("mission_manager"), "config", "mission_manager.yaml")
    search_config = os.path.join(get_package_share_directory("search"), "config", "search.yaml")
    follow_config = os.path.join(get_package_share_directory("follow_controller"), "config", "follow_controller.yaml")
    navigation_config = os.path.join(get_package_share_directory("navigation_controller"), "config", "navigation_controller.yaml")
    px4_config = os.path.join(get_package_share_directory("px4_interface"), "config", "px4.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_mock_px4",
            default_value="true",
            description="Use mock PX4 interface for stack-only bringup",
        ),
        Node(package="tracker", executable="tracker_node", name="tracker_node", output="screen", parameters=[tracker_config]),
        Node(package="target_database", executable="target_database_node", name="target_database_node", output="screen", parameters=[database_config]),
        Node(package="mission_manager", executable="mission_manager_node", name="mission_manager", output="screen", parameters=[mission_config]),
        Node(package="search", executable="search_node", name="search_node", output="screen", parameters=[search_config]),
        Node(package="follow_controller", executable="follow_controller_node", name="follow_controller_node", output="screen", parameters=[follow_config]),
        Node(package="navigation_controller", executable="navigation_controller_node", name="navigation_controller_node", output="screen", parameters=[navigation_config]),
        Node(package="px4_interface", executable="px4_interface_node", name="px4_interface_node", output="screen", parameters=[px4_config, {"use_mock": use_mock_px4}]),
    ])

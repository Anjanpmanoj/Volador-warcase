import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def launch_setup(context, *args, **kwargs):
    camera_mode = context.launch_configurations.get("camera_mode", "mock")
    video_path = context.launch_configurations.get("video_path", "")
    images_dir = context.launch_configurations.get("images_dir", "")
    gazebo_image_topic = context.launch_configurations.get("gazebo_image_topic", "/camera/image")

    detector_pkg_dir = get_package_share_directory("detector")

    if camera_mode == "gazebo":
        # Gazebo mode: ros_gz_bridge publishes Gz camera frames directly to /camera.
        # camera_frame_restamp restamps them and publishes to gazebo_image_topic.
        # detector_node subscribes to the restamped topic to process frames with correct frames/TFs.
        detector_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(detector_pkg_dir, "launch", "detector.launch.py")
            ),
            launch_arguments={"image_topic": gazebo_image_topic}.items()
        )
    else:
        # Non-Gazebo modes (mock, video, images): camera_node generates/sources frames
        # on /camera; detector_node subscribes to /camera and processes them.
        detector_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(detector_pkg_dir, "launch", "mock_detector.launch.py")
            ),
            launch_arguments={
                "camera_mode": camera_mode,
                "video_path": video_path,
                "images_dir": images_dir,
                "image_topic": "/camera",
            }.items()
        )

    return [detector_launch]


def generate_launch_description():
    camera_mode_arg = DeclareLaunchArgument(
        "camera_mode",
        default_value="mock",
        description="Camera mode: mock, video, images, gazebo"
    )
    video_path_arg = DeclareLaunchArgument(
        "video_path",
        default_value="",
        description="Path to video file"
    )
    images_dir_arg = DeclareLaunchArgument(
        "images_dir",
        default_value="",
        description="Directory containing image sequence"
    )
    gazebo_image_topic_arg = DeclareLaunchArgument(
        "gazebo_image_topic",
        default_value="/camera/image",
        description="Topic to subscribe to for Gazebo camera frames"
    )

    return LaunchDescription([
        camera_mode_arg,
        video_path_arg,
        images_dir_arg,
        gazebo_image_topic_arg,
        OpaqueFunction(function=launch_setup)
    ])

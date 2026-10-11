import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def get_world_name(world_file_path):
    try:
        with open(world_file_path, 'r') as f:
            content = f.read()
        match = re.search(r'<world\s+name=["\']([^"\']+)["\']', content)
        if match:
            return match.group(1)
    except Exception as e:
        print(f"[WARNING] Failed to parse world name from {world_file_path}: {e}")
    return 'default'

def launch_setup(context, *args, **kwargs):
    # Retrieve launch configurations to pass forward
    px4_dir = context.launch_configurations.get('px4_dir', '')
    sys_autostart = context.launch_configurations.get('sys_autostart', '4001')
    model = context.launch_configurations.get('model', 'x500')
    world = context.launch_configurations.get('world', 'uav_world.world')
    gazebo_version = context.launch_configurations.get('gazebo_version', 'auto')
    fcu_url = context.launch_configurations.get('fcu_url', 'udp://:14540@localhost:14557')
    gcs_url = context.launch_configurations.get('gcs_url', 'udp://@localhost')
    system_id = context.launch_configurations.get('system_id', '1')
    component_id = context.launch_configurations.get('component_id', '240')
    target_system_id = context.launch_configurations.get('target_system_id', '1')
    target_component_id = context.launch_configurations.get('target_component_id', '1')
    namespace = context.launch_configurations.get('namespace', 'mavros')
    spawn_pose = context.launch_configurations.get('spawn_pose', '0.0,0.0,2.0,0.0,0.0,0.0')

    # Camera configurations
    camera_mode = context.launch_configurations.get('camera_mode', 'gazebo')
    video_path = context.launch_configurations.get('video_path', '')
    images_dir = context.launch_configurations.get('images_dir', '')
    gazebo_image_topic = context.launch_configurations.get('gazebo_image_topic', '/camera/image')

    sim_dir = get_package_share_directory('simulation')

    # Resolve world path and extract world name
    if os.path.isabs(world):
        world_file_path = world
    else:
        world_file_path = os.path.join(sim_dir, 'worlds', world)

    if not os.path.isfile(world_file_path):
        if os.path.isfile(os.path.abspath(world)):
            world_file_path = os.path.abspath(world)

    world_name = get_world_name(world_file_path)
    print(f"[INFO] Resolved world file path: '{world_file_path}' (World name inside: '{world_name}')")

    # Set up GZ_SIM_RESOURCE_PATH
    px4_dir = os.path.expanduser(px4_dir)
    existing_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    additional_paths = [
        os.path.join(px4_dir, 'Tools', 'simulation', 'gz', 'models'),
        os.path.join(sim_dir, 'models'),
        os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(sim_dir)))), 'simulation', 'models'),
        os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(sim_dir)))), 'models')
    ]
    valid_paths = [p for p in additional_paths if os.path.isdir(p)]
    if existing_resource_path:
        gz_sim_resource_path = existing_resource_path + ':' + ':'.join(valid_paths)
    else:
        gz_sim_resource_path = ':'.join(valid_paths)

    # Set environment variables for PX4 and Gazebo in parent process so they are inherited
    os.environ['PX4_GZ_STANDALONE'] = '1'
    os.environ['PX4_GZ_WORLD'] = world_name
    os.environ['PX4_GZ_MODEL_POSE'] = spawn_pose
    os.environ['GZ_SIM_RESOURCE_PATH'] = gz_sim_resource_path

    print(f"[INFO] Environment variables configured:")
    print(f"  - PX4_GZ_STANDALONE: '1'")
    print(f"  - PX4_GZ_WORLD: '{world_name}'")
    print(f"  - PX4_GZ_MODEL_POSE: '{spawn_pose}'")
    print(f"  - GZ_SIM_RESOURCE_PATH: '{gz_sim_resource_path}'")

    # 1. Define PX4 Launch
    px4_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'px4.launch.py')
        ),
        launch_arguments={
            'px4_dir': px4_dir,
            'sys_autostart': sys_autostart,
            'model': model,
            'world': world,
            'spawn_pose': spawn_pose
        }.items()
    )

    # 2. Define Gazebo Launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world,
            'gazebo_version': gazebo_version
        }.items()
    )

    # 3. Define MAVROS Launch
    mavros_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'mavros.launch.py')
        ),
        launch_arguments={
            'fcu_url': fcu_url,
            'gcs_url': gcs_url,
            'system_id': system_id,
            'component_id': component_id,
            'target_system_id': target_system_id,
            'target_component_id': target_component_id,
            'namespace': namespace
        }.items()
    )

    # 4. Define Stage1 Launch (Autonomy Stack)
    # Check multiple candidate directories to locate stage1.launch.py robustly
    candidate_paths = [
        os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(sim_dir)))), 'launch', 'stage1.launch.py'),
        os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(sim_dir))), 'launch', 'stage1.launch.py'),
        '/home/adhithyan/tank_ai_ws/launch/stage1.launch.py'
    ]

    stage1_launch_action = []
    stage1_found = False
    for path in candidate_paths:
        if os.path.exists(path):
            print(f"[INFO] Found stage1.launch.py at: '{path}'")
            stage1_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path),
                launch_arguments={
                    'camera_mode': camera_mode,
                    'video_path': video_path,
                    'images_dir': images_dir,
                    'gazebo_image_topic': gazebo_image_topic
                }.items()
            )
            # Delay starting the autonomy stack to allow PX4 and MAVROS to fully initialize and connect
            stage1_launch_action = [TimerAction(
                period=8.0,
                actions=[stage1_launch]
            )]
            stage1_found = True
            break

    if not stage1_found:
        print(f"[WARNING] stage1.launch.py was not found at any of: {candidate_paths}. Autonomy stack launch skipped.")

    # Sequence MAVROS to start after PX4 has initialized (avoiding race conditions)
    delayed_mavros = TimerAction(
        period=4.0,
        actions=[mavros_launch]
    )

    # Scoped Gazebo camera topics
    gz_camera_topic = '/camera'
    gz_camera_info_topic = '/camera_info'

    # Conditionally set remappings for ROS-Gazebo Image Bridge
    if camera_mode == 'gazebo':
        bridge_remappings = []
    else:
        # Non-Gazebo modes: bridge output goes to an unused topic to avoid conflicts
        bridge_remappings = [
            (gz_camera_topic, '/gazebo/camera_unused'),
            (gz_camera_info_topic, '/gazebo/camera_info_unused')
        ]

    # Resolve Gazebo version environment variable (default to 'garden' for Gazebo Sim 7.9.0)
    gz_version_env = os.environ.get('GZ_VERSION', 'garden')

    # Merge GZ_VERSION into the current process environment to preserve LD_LIBRARY_PATH and other ROS configurations
    bridge_env = dict(os.environ)
    bridge_env['GZ_VERSION'] = gz_version_env
    # Pass GZ_PARTITION if set
    gz_partition = os.environ.get('GZ_PARTITION', '')
    if gz_partition:
        bridge_env['GZ_PARTITION'] = gz_partition

    # 5. Define ROS-Gazebo Image Bridge
    ros_gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        arguments=[
            f"{gz_camera_topic}@sensor_msgs/msg/Image[gz.msgs.Image",
            f"{gz_camera_info_topic}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        remappings=bridge_remappings,
        parameters=[{'use_sim_time': True}],
        env=bridge_env,
        output='screen'
    )

    # 6. Camera frame re-stamp node.
    #
    #    ros_gz_bridge stamps Image messages with the Gazebo-internal sensor
    #    path "x500_vision_0/mono_cam/base_link/imager" as the frame_id.
    #    That frame is NOT part of the URDF-derived TF tree, so it has no
    #    dynamic parent and the camera appears world-fixed in RViz.
    #
    #    The correct TF chain is already published by robot_state_publisher:
    #
    #        world → base_link → camera_link → camera_color_optical_frame
    #
    #    This node overwrites the incoming frame_id to "camera_color_optical_frame"
    #    so every downstream consumer (RViz, tracker) resolves the camera pose
    #    through the URDF chain, which follows the UAV correctly.
    #
    #    Only active when camera_mode == 'gazebo'; other modes publish their
    #    own images with the correct frame_id already set.
    restamp_script = os.path.join(sim_dir, 'scripts', 'camera_frame_restamp.py')
    camera_restamp_node = Node(
        package='simulation',
        executable='camera_frame_restamp',
        name='camera_frame_restamp',
        output='screen',
        parameters=[{
            'input_topic':  '/camera',
            'output_topic': '/camera/image',
            'target_frame': 'camera_color_optical_frame',
            'use_sim_time': True,
        }],
        condition=IfCondition(PythonExpression(["'", camera_mode, "' == 'gazebo'"]))
    )

    # Return the set of actions to run
    actions = [
        px4_launch,
        gazebo_launch,
        delayed_mavros,
        ros_gz_bridge_node,
        camera_restamp_node,
    ] + stage1_launch_action

    return actions

def generate_launch_description():
    default_px4_dir = os.environ.get('PX4_DIR', '/home/adhithyan/PX4-Autopilot')

    return LaunchDescription([
        # Parameterize everything
        DeclareLaunchArgument(
            'px4_dir',
            default_value=default_px4_dir,
            description='Path to PX4-Autopilot repository'
        ),
        DeclareLaunchArgument(
            'sys_autostart',
            default_value='4005',
            description='PX4 system autostart ID'
        ),
        DeclareLaunchArgument(
            'model',
            default_value='x500_vision',
            description='Vehicle model to simulate'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='battlefield.sdf',
            description='World file name or absolute path'
        ),
        DeclareLaunchArgument(
            'spawn_pose',
            default_value='0.0,0.0,2.0,0.0,0.0,0.0',
            description='UAV spawn pose: x,y,z,roll,pitch,yaw'
        ),
        DeclareLaunchArgument(
            'gazebo_version',
            default_value='auto',
            description='Gazebo version: classic, harmonic, or auto'
        ),
        DeclareLaunchArgument(
            'fcu_url',
            default_value='udp://:14540@localhost:14557',
            description='MAVLink FCU URL'
        ),
        DeclareLaunchArgument(
            'gcs_url',
            default_value='udp://@localhost',
            description='MAVLink GCS URL'
        ),
        DeclareLaunchArgument(
            'system_id',
            default_value='1',
            description='MAVROS System ID'
        ),
        DeclareLaunchArgument(
            'component_id',
            default_value='240',
            description='MAVROS Component ID'
        ),
        DeclareLaunchArgument(
            'target_system_id',
            default_value='1',
            description='Target System ID'
        ),
        DeclareLaunchArgument(
            'target_component_id',
            default_value='1',
            description='Target Component ID'
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='mavros',
            description='ROS namespace for MAVROS'
        ),
        # Camera configuration parameters
        DeclareLaunchArgument(
            'camera_mode',
            default_value='gazebo',
            description='Camera mode: gazebo, mock, video, images'
        ),
        DeclareLaunchArgument(
            'video_path',
            default_value='',
            description='Path to OpenCV video file'
        ),
        DeclareLaunchArgument(
            'images_dir',
            default_value='',
            description='Directory containing image sequence'
        ),
        DeclareLaunchArgument(
            'gazebo_image_topic',
            default_value='/camera/image',
            description='ROS topic to publish/republish Gazebo camera to'
        ),
        OpaqueFunction(function=launch_setup)
    ])

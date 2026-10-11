import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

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
    px4_dir = context.launch_configurations.get('px4_dir', '')
    sys_autostart = context.launch_configurations.get('sys_autostart', '4001')
    model = context.launch_configurations.get('model', 'x500')
    world = context.launch_configurations.get('world', 'uav_world.world')
    spawn_pose = context.launch_configurations.get('spawn_pose', '0.0,0.0,2.0,0.0,0.0,0.0')

    # Expand user directory if path starts with ~
    px4_dir = os.path.expanduser(px4_dir)

    # 1. Detect if PX4 Autopilot directory exists
    if not px4_dir or not os.path.isdir(px4_dir):
        raise RuntimeError(
            f"\n========================================================================\n"
            f"[LAUNCH ERROR] PX4 directory not found at: '{px4_dir}'\n"
            f"Please clone the PX4-Autopilot repository, set the 'PX4_DIR' environment\n"
            f"variable or override the 'px4_dir' launch argument.\n"
            f"========================================================================"
        )

    # 2. Detect if PX4 is built for SITL
    px4_binary = os.path.join(px4_dir, 'build', 'px4_sitl_default', 'bin', 'px4')
    if not os.path.isfile(px4_binary):
        raise RuntimeError(
            f"\n========================================================================\n"
            f"[LAUNCH ERROR] PX4 SITL binary not found at: '{px4_binary}'\n"
            f"PX4 is not built. Please run the following command in the PX4 directory:\n"
            f"  make px4_sitl_default none\n"
            f"========================================================================"
        )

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

    # Set up GZ_SIM_RESOURCE_PATH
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

    print(f"[INFO] Starting PX4 SITL from: {px4_dir} with Model: {model}, Autostart ID: {sys_autostart}")
    print(f"[INFO] Running in Standalone PX4 mode with target Gazebo World: '{world_name}' at Pose: '{spawn_pose}'")

    # Construct environment dictionary for PX4 ExecuteProcess
    px4_env = dict(os.environ)
    px4_env.update({
        'PX4_SYS_AUTOSTART': sys_autostart,
        'PX4_SIM_MODEL': model,
        'PX4_GZ_STANDALONE': '1',
        'PX4_GZ_WORLD': world_name,
        'PX4_GZ_MODEL_POSE': spawn_pose,
        'GZ_SIM_RESOURCE_PATH': gz_sim_resource_path,
    })

    # Pass GZ_PARTITION to PX4 process if set
    gz_partition = os.environ.get('GZ_PARTITION', '')
    if gz_partition:
        px4_env['GZ_PARTITION'] = gz_partition

    # Launch PX4 SITL using the officially recommended build-system wrapper command.
    px4_process = ExecuteProcess(
        cmd=['make', 'px4_sitl_default', 'none'],
        cwd=px4_dir,
        additional_env=px4_env,
        output='screen'
    )

    return [px4_process]

def generate_launch_description():
    # Default to env variable PX4_DIR or fallback to typical home folder path
    default_px4_dir = os.environ.get('PX4_DIR', '/home/adhithyan/PX4-Autopilot')

    return LaunchDescription([
        DeclareLaunchArgument(
            'px4_dir',
            default_value=default_px4_dir,
            description='Path to the PX4-Autopilot source directory'
        ),
        DeclareLaunchArgument(
            'sys_autostart',
            default_value='4005',
            description='PX4 System Autostart ID (e.g. 4001 for Iris, 4011 for x500, 4005 for x500_vision)'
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
        OpaqueFunction(function=launch_setup)
    ])

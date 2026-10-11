import os
import shutil
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def launch_setup(context, *args, **kwargs):
    world = context.launch_configurations.get('world', 'uav_world.world')
    gazebo_version = context.launch_configurations.get('gazebo_version', 'auto')

    # Locate package share directory for simulation
    sim_dir = get_package_share_directory('simulation')
    
    # Resolve the absolute path to the world file
    if os.path.isabs(world):
        world_path = world
    else:
        world_path = os.path.join(sim_dir, 'worlds', world)

    if not os.path.isfile(world_path):
        # Fallback to check if it's a path in the current directory or workspace
        if os.path.isfile(os.path.abspath(world)):
            world_path = os.path.abspath(world)
        else:
            raise RuntimeError(f"World file not found at: '{world_path}'")

    # Detect installed simulator interfaces
    classic_available = False
    try:
        get_package_share_directory('gazebo_ros')
        classic_available = True
    except PackageNotFoundError:
        pass

    harmonic_available = False
    try:
        get_package_share_directory('ros_gz_sim')
        harmonic_available = True
    except PackageNotFoundError:
        pass

    # Check executable binaries in PATH as well
    has_gazebo_cmd = shutil.which('gazebo') is not None or shutil.which('gzserver') is not None
    has_gz_cmd = shutil.which('gz') is not None or shutil.which('ruby') is not None

    classic_supported = classic_available or has_gazebo_cmd
    harmonic_supported = harmonic_available or has_gz_cmd

    # Auto-detect or select based on argument
    if gazebo_version == 'auto':
        if harmonic_supported:
            selected_version = 'harmonic'
        elif classic_supported:
            selected_version = 'classic'
        else:
            raise RuntimeError(
                f"\n========================================================================\n"
                f"[LAUNCH ERROR] Gazebo simulator packages not found on this system!\n"
                f"Please install Gazebo Classic (gazebo_ros) or Gazebo Harmonic (ros_gz_sim).\n"
                f"To install Gazebo Classic for ROS2 Humble:\n"
                f"  sudo apt-get install ros-humble-gazebo-ros-pkgs\n"
                f"To install Gazebo Harmonic for ROS2 Humble:\n"
                f"  sudo apt-get install ros-humble-ros-gz\n"
                f"========================================================================"
            )
    elif gazebo_version == 'classic':
        if not classic_supported:
            raise RuntimeError(
                f"\n========================================================================\n"
                f"[LAUNCH ERROR] Gazebo Classic was selected, but it is not installed.\n"
                f"Please run: sudo apt-get install ros-humble-gazebo-ros-pkgs\n"
                f"========================================================================"
            )
        selected_version = 'classic'
    elif gazebo_version == 'harmonic':
        if not harmonic_supported:
            raise RuntimeError(
                f"\n========================================================================\n"
                f"[LAUNCH ERROR] Gazebo Harmonic was selected, but it is not installed.\n"
                f"Please run: sudo apt-get install ros-humble-ros-gz\n"
                f"========================================================================"
            )
        selected_version = 'harmonic'
    else:
        raise RuntimeError(f"Unsupported Gazebo version option: '{gazebo_version}'")

    print(f"[INFO] Launching Gazebo ({selected_version}) with world: '{world_path}'")

    if selected_version == 'classic':
        # Launch Gazebo Classic
        gazebo_ros_dir = get_package_share_directory('gazebo_ros')
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros_dir, 'launch', 'gazebo.launch.py')
                ),
                launch_arguments={'world': world_path}.items()
            )
        ]
    else:
        # Launch Gazebo Harmonic
        ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
                ),
                launch_arguments={'gz_args': f"-r {world_path}"}.items()
            )
        ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='battlefield.sdf',
            description='World file name (in package worlds/ directory) or absolute path'
        ),
        DeclareLaunchArgument(
            'gazebo_version',
            default_value='auto',
            description='Gazebo version to launch: classic, harmonic, or auto (default)'
        ),
        OpaqueFunction(function=launch_setup)
    ])

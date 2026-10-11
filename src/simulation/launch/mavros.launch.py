import os
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def launch_setup(context, *args, **kwargs):
    # Retrieve launch configurations
    fcu_url = context.launch_configurations.get('fcu_url', 'udp://:14540@localhost:14557')
    gcs_url = context.launch_configurations.get('gcs_url', 'udp://@localhost')
    system_id = int(context.launch_configurations.get('system_id', '1'))
    component_id = int(context.launch_configurations.get('component_id', '240'))
    target_system_id = int(context.launch_configurations.get('target_system_id', '1'))
    target_component_id = int(context.launch_configurations.get('target_component_id', '1'))
    namespace = context.launch_configurations.get('namespace', 'mavros')

    # Detect if MAVROS package is installed
    try:
        mavros_dir = get_package_share_directory('mavros')
    except PackageNotFoundError:
        raise RuntimeError(
            f"\n========================================================================\n"
            f"[LAUNCH ERROR] MAVROS package not found!\n"
            f"Please ensure MAVROS is installed. You can install it with:\n"
            f"  sudo apt-get install ros-humble-mavros ros-humble-mavros-extras\n"
            f"========================================================================"
        )

    # Locate default config YAML files provided by MAVROS
    config_yaml = os.path.join(mavros_dir, 'launch', 'px4_config.yaml')
    pluginlists_yaml = os.path.join(mavros_dir, 'launch', 'px4_pluginlists.yaml')

    if not os.path.isfile(config_yaml) or not os.path.isfile(pluginlists_yaml):
        # Fallback to look if they exist in the share directory of the package
        raise RuntimeError(
            f"[LAUNCH ERROR] MAVROS config files not found in share directory: {mavros_dir}/launch"
        )

    print(f"[INFO] Launching MAVROS node under namespace: '{namespace}' connecting to: '{fcu_url}'")

    # Launch MAVROS node
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace=namespace,
        output='screen',
        parameters=[
            config_yaml,
            pluginlists_yaml,
            {
                'fcu_url': fcu_url,
                'gcs_url': gcs_url,
                'system_id': system_id,
                'component_id': component_id,
                'target_system_id': target_system_id,
                'target_component_id': target_component_id,
            }
        ]
    )

    return [mavros_node]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'fcu_url',
            default_value='udp://:14540@localhost:14557',
            description='MAVLink FCU connection URL'
        ),
        DeclareLaunchArgument(
            'gcs_url',
            default_value='udp://@localhost',
            description='MAVLink GCS connection URL'
        ),
        DeclareLaunchArgument(
            'system_id',
            default_value='1',
            description='System ID of MAVROS node'
        ),
        DeclareLaunchArgument(
            'component_id',
            default_value='240',
            description='Component ID of MAVROS node'
        ),
        DeclareLaunchArgument(
            'target_system_id',
            default_value='1',
            description='Target autopilot System ID'
        ),
        DeclareLaunchArgument(
            'target_component_id',
            default_value='1',
            description='Target autopilot Component ID'
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='mavros',
            description='ROS namespace for MAVROS node'
        ),
        OpaqueFunction(function=launch_setup)
    ])

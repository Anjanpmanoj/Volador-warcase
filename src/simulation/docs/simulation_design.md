# Simulation Package Design Documentation

This package implements the digital validation environment, integrating PX4 Software-in-the-Loop (SITL), Gazebo, MAVROS, and the ROS 2 autonomous navigation/perception node graph.

## Package Structure

- **worlds/**: Contains Gazebo world specifications (`uav_world.world`) setting up basic gravity, ground plane, lighting, and physics step size/rate parameters.
- **models/**: Contains Gazebo physical models, including the red sphere ground target (`uav_target`) used for digital tracking validation.
- **configs/**: Holds configuration parameter overrides (`simulation_config.yaml`) for vehicle spawn poses and simulation rates.
- **launch/**: Holds the launcher scripts:
  - `sitl.launch.py`: Fires up PX4 SITL and binds the MAVROS bridge communication layer.
  - `gazebo.launch.py`: Starts Gazebo using our customized world file.
  - `simulation.launch.py`: Unified launcher orchestrating the PX4 SITL, Gazebo environment, MAVROS nodes, and our full ROS 2 stage 1 autonomy graph in one command.

## Autopilot & Simulator Abstraction
All nodes in the system communicate via abstract ROS 2 topics and actions, remaining agnostic to the underlying hardware or simulation engine:
- Only the `px4_interface_node` has access to the actual physical/simulation backend (MAVROS or integrated kinematics mock solver).
- If the physical simulator (Gazebo/PX4) is not running, the system automatically falls back to internal vehicle and target kinematics solvers, enabling full software-in-the-loop validation under head-free and headless testing setups.

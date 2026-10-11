# UAV Autonomy Stack: Installation and Running Guide

This document provides a comprehensive guide on how to set up the system prerequisites, install the required dependencies (with exact versions), build the workspace, and run the complete autonomy stack on a new/different machine.

---

## 1. System Requirements & Dependency Versions

The following software versions must be used to ensure full compatibility with the autonomy stack:

| Component | Required Version | Package/Distribution Name | Notes |
| :--- | :--- | :--- | :--- |
| **Operating System** | Ubuntu 22.04 LTS | Jammy Jellyfish | Standard desktop environment |
| **ROS 2** | Humble Hawksbill | `ros-humble-desktop` | ROS 2 middleware environment |
| **Gazebo** | Garden (1.0.0) | `gz-garden` | Simulation engine |
| **ROS 2 Gazebo Bridge** | 0.244.11 | `ros-humble-ros-gzgarden-*` | Bridges ROS 2 and Gazebo Garden |
| **MAVROS** | 2.14.0 | `ros-humble-mavros*` | MAVLink-to-ROS 2 bridge |
| **ONNX Runtime (C++)** | 1.18.0 | `onnxruntime-linux-x64-1.18.0` | C++ libraries for YOLO inference |
| **OpenCV** | 4.5.4 | `libopencv-dev` | Computer vision dependency |
| **PX4 Autopilot** | v1.15.0 | Release v1.15.0 Tag | Flight Control Software |

---

## 2. Installation Instructions

Follow these step-by-step commands to install the dependencies on a fresh Ubuntu 22.04 machine.

### Step 2.1: Install ROS 2 Humble
Configure the Ubuntu repositories and install the ROS 2 Humble Desktop environment:
```bash
# 1. Enable Ubuntu Universe repository
sudo apt-get update && sudo apt-get install -y software-properties-common
sudo add-apt-repository universe

# 2. Add the ROS 2 GPG key
sudo apt-get update && sudo apt-get install -y curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

# 3. Add the repository to your sources list
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 4. Install ROS 2 Humble Desktop and development tools
sudo apt-get update
sudo apt-get install -y ros-humble-desktop ros-dev-tools python3-colcon-common-extensions
```

### Step 2.2: Install Gazebo Garden
Install Gazebo Garden from the official Open Source Robotics Foundation (OSRF) repositories:
```bash
# 1. Install prerequisites
sudo apt-get update && sudo apt-get install -y lsb-release gnupg

# 2. Download and add the Gazebo GPG key
sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs.osrfoundation.org-keyring.gpg

# 3. Add Gazebo stable repository
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs.osrfoundation.org-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

# 4. Install Gazebo Garden
sudo apt-get update
sudo apt-get install -y gz-garden
```

### Step 2.3: Install MAVROS and Foxglove Bridge
```bash
# 1. Install MAVROS packages
sudo apt-get update
sudo apt-get install -y ros-humble-mavros ros-humble-mavros-extras ros-humble-mavros-msgs

# 2. Install Foxglove bridge for visualization interface
sudo apt-get install -y ros-humble-foxglove-bridge

# 3. Install GeographicLib Datasets (Critical for MAVROS GPS home/coordinates)
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
```

### Step 2.4: Install ROS 2 Gazebo Garden Bridge
Installs the specialized communication bridges for Gazebo Garden and ROS 2 Humble:
```bash
sudo apt-get update
sudo apt-get install -y \
  ros-humble-ros-gzgarden-bridge \
  ros-humble-ros-gzgarden-image \
  ros-humble-ros-gzgarden-interfaces \
  ros-humble-ros-gzgarden-sim
```

### Step 2.5: Install ONNX Runtime C++ (v1.18.0)
The detection node compiles using the ONNX Runtime C++ headers and libraries. 
```bash
# 1. Download precompiled library archive for Linux x64
wget https://github.com/microsoft/onnxruntime/releases/download/v1.18.0/onnxruntime-linux-x64-1.18.0.tgz

# 2. Extract the archive into your home directory (or custom path)
tar -xvf onnxruntime-linux-x64-1.18.0.tgz -C ~/

# 3. Set the environment variable so CMake can find it during workspace build
export ONNXRUNTIME_DIR=$HOME/onnxruntime-linux-x64-1.18.0
echo "export ONNXRUNTIME_DIR=$HOME/onnxruntime-linux-x64-1.18.0" >> ~/.bashrc
```

### Step 2.6: Download and Configure PX4 Autopilot (v1.15.0)
```bash
# 1. Clone the repository in the home directory
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot

# 2. Check out target version tag
git checkout v1.15.0
git submodule update --init --recursive

# 3. Run PX4 ubuntu setup scripts (specify Garden for GZ_VERSION)
export GZ_VERSION=garden
bash Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools
```

---

## 3. Workspace Build & Configuration

Once all dependencies are installed on the target machine, follow these steps to configure the model files and build the workspace.

### Step 3.1: Model Patching (Injected Camera plugins)
Run the automated patching script to inject the camera sensor and Gazebo odometry publisher plugins into the flight vehicle model SDF description within PX4-Autopilot:
```bash
python3 scripts/update_sdf.py
```
> [!NOTE]
> This updates the `model.sdf` located at `~/PX4-Autopilot/Tools/simulation/gz/models/x500_vision/model.sdf` to bind the `mono_cam` model and joint mapping.

### Step 3.2: Compile the ROS 2 Workspace
```bash
cd ~/tank_ai_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

---

## 4. Run Guide: Master Sequence of Commands

Here is the start-to-finish sequence of commands to clean lingering processes, launch the simulation, and operate the target tracking state machine.

### Step 4.1: Check and Kill Lingering Processes
Avoid port conflicts (TCP/UDP or Gazebo server locks) by running a clean kill command prior to launching the simulation:
```bash
# Check if any ROS 2/PX4/Gazebo nodes are active
ros2 node list
pgrep -fl px4
pgrep -fl gz
pgrep -fl micro-xrce-dds

# Kill all lingering background processes
killall -9 ros2 ros2_daemon gzserver gzclient python3 micro_xrce_dds_client 2>/dev/null; pkill -9 -f ros2; pkill -9 -f gz; pkill -9 -f gazebo; pkill -9 -f micro_xrce_dds
```

### Step 4.2: Launch the Autonomy Stack & Simulation
Choose either the Unified (master) launcher or the Decoupled approach.

#### Option A: Unified Bring-Up (Runs everything in one terminal)
```bash
export PX4_DIR=$HOME/PX4-Autopilot
export GZ_VERSION=garden
cd ~/tank_ai_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# Run complete system launcher utilizing the battlefield.sdf world
ros2 launch launch/complete_system.launch.py camera_mode:=gazebo world:=battlefield.sdf
```

#### Option B: Decoupled Bring-Up (Highly Recommended)
*   **Terminal 1 (Simulation & PX4 SITL):**
    ```bash
    export PX4_DIR=$HOME/PX4-Autopilot
    export GZ_VERSION=garden
    cd ~/tank_ai_ws
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    ros2 launch simulation simulation.launch.py model:=x500_vision world:=battlefield.sdf
    ```

*   **Terminal 2 (Autonomy Stack):**
    ```bash
    cd ~/tank_ai_ws
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    ros2 launch simulation autonomy_stack.launch.py use_mock_px4:=false camera_mode:=gazebo
    ```

*   **Terminal 3 (Debug/Visualizers):**
    ```bash
    cd ~/tank_ai_ws
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    ros2 launch debug_interface debug.launch.py rviz:=true foxglove:=true
    ```

### Step 4.3: Arm the UAV & Enable Offboard Mode
Run these commands in a separate shell to take off:
```bash
# 1. Arm the drone
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"

# 2. Enable Offboard Flight Mode
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'OFFBOARD'}"

# 3. Verify state
ros2 topic echo /mavros/state
# Expect: 'connected: True', 'armed: True', and 'mode: "OFFBOARD"'
```

### Step 4.4: Check Detections and Tracks
Verify that YOLO ONNX inference and tracking packages are active:
```bash
# Check YOLO ONNX Detector outputs
ros2 topic echo /targets/detections

# Check ByteTrack Associated Tracks
ros2 topic echo /targets/tracked
```

### Step 4.5: Select a Target
Lock onto a target (e.g., target ID `1`) to transition the Mission Manager into the follow/tracking mode:
```bash
# Option 1: Operator Interface Node (Recommended)
ros2 run operator_interface target_selection_publisher --ros-args -p target_id:=1

# Option 2: Direct service call
ros2 service call /mission/select_target messages/srv/SelectTarget "{target_id: 1}"
```

### Step 4.6: Clear Target / Resume Patrol
To clear a locked target and resume patrol/IDLE:
```bash
ros2 service call /resume_patrol messages/srv/ResumePatrol {}
```

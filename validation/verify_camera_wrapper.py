import sys
import rclpy
import runpy

# Extract ROS arguments and standard arguments
ros_args = []
standard_args = []
is_ros = False

# The first argument is the script name
standard_args.append(sys.argv[0])

for arg in sys.argv[1:]:
    if arg == '--ros-args':
        is_ros = True
    if is_ros:
        ros_args.append(arg)
    else:
        standard_args.append(arg)

# Override sys.argv with standard arguments for argparse
sys.argv = standard_args

# Initialize rclpy with ROS arguments
rclpy.init(args=ros_args)

# Override rclpy.init to prevent the duplicate context initialization crash
rclpy.init = lambda *args, **kwargs: None

# Execute the original verification script
runpy.run_path('/home/adhithyan/tank_ai_ws/validation/verify_camera.py', run_name='__main__')

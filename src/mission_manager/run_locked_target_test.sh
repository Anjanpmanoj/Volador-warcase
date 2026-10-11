#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/adhithyan/tank_ai_ws/install/setup.bash
ros2 run mission_manager mission_manager_node &
NODE_PID=$!
sleep 2
python3 /home/adhithyan/tank_ai_ws/src/mission_manager/test_locked_target_flow.py
EXIT_CODE=$?
kill $NODE_PID
exit $EXIT_CODE

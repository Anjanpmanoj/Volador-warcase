#!/bin/bash
# Professional Rosbag recorder helper script for UAV Target Detection Debugging

BAG_NAME=${1:-"uav_debug_session"}
echo "Starting professional target detection debug recording..."
echo "Recording to bag: ${BAG_NAME}"

ros2 bag record \
  /camera/image \
  /detector/annotated_image \
  /targets/detections \
  /targets/tracked \
  /targets/history \
  /mission/state \
  /control/search_command \
  /control/follow_command \
  /vehicle/command \
  /telemetry/state \
  /health/detector \
  /health/tracker \
  /system/events \
  /system/log \
  /tf \
  /tf_static \
  /clock \
  -o "${BAG_NAME}"

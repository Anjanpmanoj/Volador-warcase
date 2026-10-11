cmake_minimum_required(VERSION 3.8)
project(simulation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch worlds models configs rviz scripts
  DESTINATION share/${PROJECT_NAME}
)

# Install camera_frame_restamp.py into lib/simulation/ so that
# `ros2 run simulation camera_frame_restamp` can locate it.
install(
  PROGRAMS scripts/camera_frame_restamp.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME camera_frame_restamp
)

ament_package()


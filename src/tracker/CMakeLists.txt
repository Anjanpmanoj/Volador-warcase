cmake_minimum_required(VERSION 3.8)
project(tracker)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(messages REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# ONNX Runtime dependency path (default path inside Jetson/WSL setup)
set(ONNXRUNTIME_DIR "/home/adhithyan/onnxruntime-linux-x64-1.18.0" CACHE PATH "Path to ONNX Runtime")
if(DEFINED ENV{ONNXRUNTIME_DIR})
  set(ONNXRUNTIME_DIR $ENV{ONNXRUNTIME_DIR})
endif()

include_directories(
  include
  ${ONNXRUNTIME_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(tracker_node
  src/tracker_node.cpp
  src/detection_manager.cpp
  src/association_manager.cpp
  src/velocity_estimator.cpp
  src/track_manager.cpp
  src/event_manager.cpp
  src/log_manager.cpp
  src/tracker.cpp
  src/bytetrack_tracker.cpp
  src/ostrack_tracker.cpp
)

target_link_libraries(tracker_node
  ${OpenCV_LIBRARIES}
  ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so
)

set_target_properties(tracker_node PROPERTIES
  BUILD_RPATH "${ONNXRUNTIME_DIR}/lib"
  INSTALL_RPATH "${ONNXRUNTIME_DIR}/lib"
)

ament_target_dependencies(tracker_node
  rclcpp
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  messages
  sensor_msgs
  cv_bridge
)

install(TARGETS tracker_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()

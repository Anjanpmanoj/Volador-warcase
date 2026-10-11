cmake_minimum_required(VERSION 3.8)
project(px4_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ─────────────────────────────────────────────
# Dependencies
# ─────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(messages REQUIRED)

# ─────────────────────────────────────────────
# Generate custom interface TelemetryState.msg
# ─────────────────────────────────────────────
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TelemetryState.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

# ─────────────────────────────────────────────
# Include directories
# ─────────────────────────────────────────────
include_directories(
  include
)

# ─────────────────────────────────────────────
# Main executable
# ─────────────────────────────────────────────
add_executable(px4_interface_node
  # Entry point
  src/px4_interface_node.cpp

  # Core command pipeline
  src/command_validator.cpp
  src/command_translator.cpp

  # Connection & mode management
  src/connection_monitor.cpp
  src/mode_manager.cpp

  # Telemetry
  src/telemetry_publisher.cpp

  # Diagnostics utilities
  src/event_manager.cpp
  src/log_manager.cpp
  src/health_manager.cpp
)

ament_target_dependencies(px4_interface_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  messages
)

# Link the package's own generated message typesupport (modern API)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)
target_link_libraries(px4_interface_node "${cpp_typesupport_target}")

# ─────────────────────────────────────────────
# Install
# ─────────────────────────────────────────────
install(
  TARGETS px4_interface_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(debug_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(messages REQUIRED)
find_package(px4_interface REQUIRED)

# Add executable
add_executable(
  debug_visualization_node
  src/debug_visualization_node.cpp
)

# Set dependencies
ament_target_dependencies(
  debug_visualization_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  diagnostic_msgs
  tf2
  tf2_ros
  messages
  px4_interface
)

# Install executable
install(
  TARGETS
    debug_visualization_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install resource directories
install(
  DIRECTORY
    launch
    config
    rviz
    urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

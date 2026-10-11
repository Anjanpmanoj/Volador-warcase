cmake_minimum_required(VERSION 3.8)
project(navigation_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(messages REQUIRED)

include_directories(
  include
)

add_executable(navigation_controller_node
  src/navigation_controller_node.cpp
  src/search_controller.cpp
  src/safety_manager.cpp
  src/command_limiter.cpp
  src/event_manager.cpp
  src/log_manager.cpp
  src/health_manager.cpp
)

ament_target_dependencies(navigation_controller_node
  rclcpp
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  messages
)

install(
  TARGETS navigation_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

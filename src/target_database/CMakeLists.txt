cmake_minimum_required(VERSION 3.8)
project(target_database)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

find_package(messages REQUIRED)

add_executable(
  target_database_node

  src/target_database_node.cpp

  src/track_manager.cpp
  src/target_store.cpp
  src/history_manager.cpp
  src/age_manager.cpp
  src/event_manager.cpp
  src/health_manager.cpp
)

target_include_directories(
  target_database_node
  PUBLIC
    include
)

ament_target_dependencies(
  target_database_node

  rclcpp

  std_msgs
  geometry_msgs
  builtin_interfaces

  messages
)

install(
  TARGETS
    target_database_node

  DESTINATION
    lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    include/

  DESTINATION
    include
)

install(
  DIRECTORY
    launch
    config

  DESTINATION
    share/${PROJECT_NAME}
)

ament_package()
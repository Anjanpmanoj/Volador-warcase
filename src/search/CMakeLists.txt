cmake_minimum_required(VERSION 3.8)
project(search)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(messages REQUIRED)

include_directories(include)

add_executable(search_node
  src/search_node.cpp
  src/prediction_manager.cpp
  src/search_pattern_manager.cpp
  src/reacquisition_manager.cpp
  src/timeout_manager.cpp
  src/event_manager.cpp
  src/log_manager.cpp
)

ament_target_dependencies(search_node
  rclcpp
  rclcpp_action
  std_msgs
  messages
)

install(TARGETS search_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()

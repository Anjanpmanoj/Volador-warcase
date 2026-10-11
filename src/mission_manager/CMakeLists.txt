cmake_minimum_required(VERSION 3.8)
project(mission_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(messages REQUIRED)
find_package(rclcpp_action REQUIRED)

include_directories(include)

add_executable(mission_manager_node
  src/mission_manager_node.cpp
  src/state_machine.cpp
  src/transition_manager.cpp
  src/target_selector.cpp
  src/event_processor.cpp
  src/log_manager.cpp
  src/action_manager.cpp
  src/health_manager.cpp
)

ament_target_dependencies(mission_manager_node
  rclcpp
  std_msgs
  messages
  rclcpp_action
)

install(TARGETS mission_manager_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config docs DESTINATION share/${PROJECT_NAME})

ament_package()

cmake_minimum_required(VERSION 3.8)
project(operator_interface)

include_directories(include)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(messages REQUIRED)

add_executable(
  operator_interface_node
  src/operator_interface_node.cpp
  src/target_display_manager.cpp
  src/selection_manager.cpp
  src/command_manager.cpp
  src/event_manager.cpp
  src/log_manager.cpp
  src/health_manager.cpp
)

ament_target_dependencies(
  operator_interface_node
  rclcpp
  std_msgs
  messages
)

add_executable(
  target_selection_publisher
  src/target_selection_publisher.cpp
)

ament_target_dependencies(
  target_selection_publisher
  rclcpp
  std_msgs
  messages
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)

  # the following line skips cpplint
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()

install(
  TARGETS
    operator_interface_node
    target_selection_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    config
    launch
    docs
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
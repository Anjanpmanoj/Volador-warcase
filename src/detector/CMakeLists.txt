cmake_minimum_required(VERSION 3.8)
project(detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(messages REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(px4_interface REQUIRED) # Kept for workspace build order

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

# 1. Main Detector Node Executable
add_executable(detector_node
  src/detector_node.cpp
  src/preprocessor.cpp
  src/onnx_engine.cpp
  src/postprocessor.cpp
  src/main.cpp
)

target_link_libraries(detector_node
  ${OpenCV_LIBRARIES}
  ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so
)

set_target_properties(detector_node PROPERTIES
  BUILD_RPATH "${ONNXRUNTIME_DIR}/lib"
  INSTALL_RPATH "${ONNXRUNTIME_DIR}/lib"
)

ament_target_dependencies(detector_node
  rclcpp
  sensor_msgs
  messages
  cv_bridge
)

# 2. Mock Camera Node (For simulation / testing camera stream)
add_executable(camera_node
  src/camera_node.cpp
)

target_link_libraries(camera_node
  ${OpenCV_LIBRARIES}
)

ament_target_dependencies(camera_node
  rclcpp
  sensor_msgs
  cv_bridge
)

# Install rules
install(
  TARGETS detector_node camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# 3. Unit Tests
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  
  ament_add_gtest(test_detector
    test/test_detector.cpp
    src/preprocessor.cpp
    src/postprocessor.cpp
  )
  
  target_include_directories(test_detector PRIVATE
    include
    ${OpenCV_INCLUDE_DIRS}
  )
  
  target_link_libraries(test_detector
    ${OpenCV_LIBRARIES}
  )
  
  ament_target_dependencies(test_detector
    rclcpp
    sensor_msgs
    messages
    cv_bridge
  )
endif()

ament_package()

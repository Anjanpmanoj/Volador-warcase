cmake_minimum_required(VERSION 3.8)
project(messages)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}

# Messages

"msg/Detection.msg"
"msg/DetectionArray.msg"

"msg/TrackedTarget.msg"
"msg/TrackedTargetArray.msg"
"msg/TargetState.msg"
"msg/TargetStateArray.msg"
"msg/ObservationPoint.msg"
"msg/TrackerDiagnostics.msg"

"msg/TargetHistory.msg"
"msg/SelectedTarget.msg"

"msg/MissionState.msg"
"msg/SearchCommand.msg"
"msg/VelocityCommand.msg"

"msg/HealthStatus.msg"
"msg/Heartbeat.msg"
"msg/NodeStatus.msg"
"msg/ParameterChange.msg"

"msg/SystemLog.msg"
"msg/SystemEvent.msg"

# Services

"srv/SelectTarget.srv"
"srv/ResetTracker.srv"
"srv/ResumePatrol.srv"
"srv/CancelSearch.srv"

# Actions

"action/FollowTarget.action"
"action/SearchTarget.action"

DEPENDENCIES
std_msgs
geometry_msgs
builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
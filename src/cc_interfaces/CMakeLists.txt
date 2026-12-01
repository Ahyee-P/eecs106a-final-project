cmake_minimum_required(VERSION 3.8)
project(cc_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HoleState.msg"
  "msg/BoardState.msg"
  "msg/RegistrationStatus.msg"
  "msg/SegmentMetrics.msg"
  "srv/ScanBoard.srv"
  "srv/RegisterBoard.srv"
  "action/MoveBall.action"
  "action/MpcSegment.action"
  "action/GoToNamedPose.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

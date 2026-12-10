cmake_minimum_required(VERSION 3.8)
project(tt02_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LineXY.msg" "msg/LaneObservation.msg" "msg/SignDetection.msg" "msg/SignDetections.msg"
  "msg/DriveState.msg" "msg/ControlState.msg"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

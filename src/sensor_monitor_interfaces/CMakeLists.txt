cmake_minimum_required(VERSION 3.8)
project(sensor_monitor_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Measurement.msg"
  "msg/SafetyState.msg"
  "msg/Detection.msg"
  "srv/ResetFault.srv"
  DEPENDENCIES std_msgs
)

ament_package()
cmake_minimum_required(VERSION 3.8)
project(sensor_monitor_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf worlds config maps
  DESTINATION share/${PROJECT_NAME})

ament_package()
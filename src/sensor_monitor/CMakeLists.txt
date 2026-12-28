cmake_minimum_required(VERSION 3.8)
project(sensor_monitor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_monitor_interfaces REQUIRED)


add_executable(sensor_node src/sensor_node.cpp)
ament_target_dependencies(sensor_node rclcpp sensor_monitor_interfaces)

add_executable(patrol_node src/patrol_node.cpp)
ament_target_dependencies(patrol_node rclcpp rclcpp_action nav2_msgs)


add_library(sensor_monitor_components SHARED
  src/supervisor_node.cpp
  src/thermal_node.cpp
  src/monitor_node.cpp)
target_include_directories(sensor_monitor_components PRIVATE include)
ament_target_dependencies(sensor_monitor_components
  rclcpp
  rclcpp_components
  rclcpp_lifecycle
  lifecycle_msgs
  diagnostic_msgs
  diagnostic_updater
  geometry_msgs
  nav_msgs
  sensor_monitor_interfaces)


rclcpp_components_register_node(sensor_monitor_components
  PLUGIN "sensor_monitor::SupervisorNode" EXECUTABLE supervisor_node)
rclcpp_components_register_node(sensor_monitor_components
  PLUGIN "sensor_monitor::ThermalNode" EXECUTABLE thermal_node)
rclcpp_components_register_node(sensor_monitor_components
  PLUGIN "sensor_monitor::MonitorNode" EXECUTABLE monitor_node)

install(TARGETS sensor_monitor_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS
  sensor_node
  patrol_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_safety_logic test/test_safety_logic.cpp)
  target_include_directories(test_safety_logic PRIVATE include)

  ament_add_gtest(test_thermal_model test/test_thermal_model.cpp)
  target_include_directories(test_thermal_model PRIVATE include)


  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_supervisor_integration.py TIMEOUT 90)
endif()

ament_package()
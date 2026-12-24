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
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_monitor_interfaces REQUIRED)

add_executable(sensor_node src/sensor_node.cpp)
ament_target_dependencies(sensor_node rclcpp sensor_monitor_interfaces)

add_executable(monitor_node src/monitor_node.cpp)
ament_target_dependencies(monitor_node rclcpp sensor_monitor_interfaces)

add_executable(supervisor_node src/supervisor_node.cpp)
ament_target_dependencies(supervisor_node rclcpp geometry_msgs sensor_monitor_interfaces)
target_include_directories(supervisor_node PRIVATE include)

add_executable(thermal_node src/thermal_node.cpp)
ament_target_dependencies(thermal_node rclcpp nav_msgs sensor_monitor_interfaces)
target_include_directories(thermal_node PRIVATE include)

add_executable(patrol_node src/patrol_node.cpp)
ament_target_dependencies(patrol_node rclcpp rclcpp_action nav2_msgs)

install(TARGETS
  sensor_node
  monitor_node
  supervisor_node
  thermal_node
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
endif()

ament_package()
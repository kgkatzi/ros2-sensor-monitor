cmake_minimum_required(VERSION 3.8)
project(sensor_monitor_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(sensor_monitor_interfaces REQUIRED)

add_executable(vision_node src/vision_node.cpp)
ament_target_dependencies(vision_node rclcpp sensor_msgs cv_bridge sensor_monitor_interfaces)
target_include_directories(vision_node PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vision_node ${OpenCV_LIBS})

add_executable(visual_servo_node src/visual_servo_node.cpp)
ament_target_dependencies(visual_servo_node rclcpp geometry_msgs sensor_monitor_interfaces)
target_include_directories(visual_servo_node PRIVATE include)

install(TARGETS
  vision_node
  visual_servo_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_servo_logic test/test_servo_logic.cpp)
  target_include_directories(test_servo_logic PRIVATE include)

  ament_add_gtest(test_color_detector test/test_color_detector.cpp)
  target_include_directories(test_color_detector PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_color_detector ${OpenCV_LIBS})
endif()

ament_package()
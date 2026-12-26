cmake_minimum_required(VERSION 3.8)
project(robot CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_interfaces REQUIRED)

# Tous les nœuds dans une bibliothèque
add_library(robot_nodes
  src/sensor/imu.cpp
  src/sensor/lidar.cpp
  src/sensor/ultrason.cpp
  src/sensor/sensor.cpp
  src/motor/speed.cpp
  src/motor/encoder.cpp
  src/motor/angular.cpp
  src/motor/motor.cpp
  src/motor/kinematics.cpp
  src/driver/bno08x.cpp
  src/driver/ydlidar_x4.cpp
  src/driver/hcsr04.cpp
  src/driver/mega_link.cpp
  src/driver/worker.cpp
  src/driver/usb_ports.cpp
  src/rover.cpp
  src/lift.cpp
  src/obstacle.cpp
  src/debug.cpp
)
target_include_directories(robot_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(robot_nodes PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${robot_interfaces_TARGETS}
  robot_common::robot_common
)
# rclcpp est très long à compiler : le faire une seule fois pour tous les fichiers
target_precompile_headers(robot_nodes PRIVATE <rclcpp/rclcpp.hpp>)

# L'exécutable : juste le main, lié à la bibliothèque
add_executable(robot src/main.cpp)
target_link_libraries(robot robot_nodes)

install(TARGETS robot DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bno08x test/test_bno08x.cpp)
  target_link_libraries(test_bno08x robot_nodes)
  ament_add_gtest(test_ydlidar_x4 test/test_ydlidar_x4.cpp)
  target_link_libraries(test_ydlidar_x4 robot_nodes util)
  ament_add_gtest(test_worker test/test_worker.cpp)
  target_link_libraries(test_worker robot_nodes)
  # Les nœuds ensemble, avec un Mega et une IMU simulés. OFF : invisible des autres programmes ROS
  ament_add_gtest(test_nodes test/test_nodes.cpp ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  target_link_libraries(test_nodes robot_nodes util)
  ament_add_gtest(test_lift test/test_lift.cpp)
  target_link_libraries(test_lift robot_nodes)
  ament_add_gtest(test_obstacle test/test_obstacle.cpp)
  target_link_libraries(test_obstacle robot_nodes)
  ament_add_gtest(test_motor test/test_motor.cpp)
  target_link_libraries(test_motor robot_nodes util)
endif()

ament_package()

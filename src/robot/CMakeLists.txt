cmake_minimum_required(VERSION 3.8)
project(robot CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(robot_common REQUIRED)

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
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${tf2_msgs_TARGETS}
  robot_common::robot_common
)
# rclcpp est très long à compiler : le faire une seule fois pour tous les fichiers
target_precompile_headers(robot_nodes PRIVATE <rclcpp/rclcpp.hpp>)

# L'exécutable : juste le main, lié à la bibliothèque
add_executable(robot src/main.cpp)
target_link_libraries(robot robot_nodes)

install(TARGETS robot DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
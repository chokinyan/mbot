cmake_minimum_required(VERSION 3.8)
project(robot CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)

# Tous les nœuds dans une bibliothèque
add_library(robot_nodes
  src/sensor/imu.cpp
  src/sensor/lidar.cpp
  src/sensor/ultrason.cpp
  src/motor/speed.cpp
  src/motor/encoder.cpp
  src/motor/angular.cpp
  src/driver/bno08x.cpp
  src/driver/ydlidar_x4.cpp
  src/driver/hcsr04.cpp
  src/driver/mega_link.cpp
  src/driver/worker.cpp
  src/driver/usb_ports.cpp
)
target_include_directories(robot_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(robot_nodes PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${robot_interfaces_TARGETS}
)

# L'exécutable : juste le main, lié à la bibliothèque
add_executable(robot src/main.cpp)
target_link_libraries(robot robot_nodes)

install(TARGETS robot DESTINATION lib/${PROJECT_NAME})

ament_package()
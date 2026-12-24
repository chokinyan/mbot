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

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bno08x test/test_bno08x.cpp)
  target_link_libraries(test_bno08x robot_nodes)
  ament_add_gtest(test_ydlidar_x4 test/test_ydlidar_x4.cpp)
  target_link_libraries(test_ydlidar_x4 robot_nodes util)
endif()

ament_package()

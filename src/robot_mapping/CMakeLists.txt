cmake_minimum_required(VERSION 3.8)
project(robot_mapping CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(mapping_bridge src/mapping_bridge.cpp)
target_include_directories(mapping_bridge PRIVATE include)
target_link_libraries(mapping_bridge
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  robot_common::robot_common
  ${robot_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

install(TARGETS mapping_bridge DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_odometry test/test_odometry.cpp)
  target_include_directories(test_odometry PRIVATE include)
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(robot_common CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

# Seulement des en-têtes, partagés par nos paquets
add_library(robot_common INTERFACE)
target_include_directories(robot_common INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(robot_common INTERFACE rclcpp::rclcpp)

install(TARGETS robot_common EXPORT export_${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_params test/test_params.cpp ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  target_link_libraries(test_params robot_common)
endif()

ament_package()

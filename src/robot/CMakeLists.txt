cmake_minimum_required(VERSION 3.8)
project(robot CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(spammer src/main.cpp)
target_link_libraries(spammer rclcpp::rclcpp ${std_msgs_TARGETS})

install(TARGETS spammer DESTINATION lib/${PROJECT_NAME})

ament_package()

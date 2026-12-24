cmake_minimum_required(VERSION 3.8)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/motor/MotorState.msg"
  "msg/motor/Encoder.msg"
  "msg/sensor/UltraSon.msg"
  "msg/sensor/Imu.msg"
  "msg/sensor/Lidar.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

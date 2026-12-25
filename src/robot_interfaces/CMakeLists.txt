cmake_minimum_required(VERSION 3.8)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/motor/MotorState.msg"
  "msg/motor/Encoder.msg"
  "msg/motor/DriveCmd.msg"
  "msg/motor/Motors.msg"
  "msg/sensor/UltraSon.msg"
  "msg/sensor/Imu.msg"
  "msg/sensor/ImuMotion.msg"
  "msg/sensor/ImuEvent.msg"
  "msg/sensor/Lidar.msg"
  "msg/sensor/Sensors.msg"
  "msg/RoverState.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

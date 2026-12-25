#pragma once

#include "robot/node.hpp"

#include <array>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/imu.hpp>
#include <robot_interfaces/msg/imu_motion.hpp>
#include <robot_interfaces/msg/lidar.hpp>
#include <robot_interfaces/msg/sensors.hpp>
#include <robot_interfaces/msg/ultra_son.hpp>

namespace robot::sensor {

// Rassemble imu, lidar et ul en un seul message pour main
class SensorNode : public rclcpp::Node {
  public:
    explicit SensorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    using Clock = std::chrono::steady_clock;

    void publish();

    robot_interfaces::msg::Sensors state_;
    Clock::time_point imu_time_{}, lidar_time_{};
    std::array<Clock::time_point, ULTRASON_NUMBERS> ul_time_{};

    rclcpp::Subscription<robot_interfaces::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<robot_interfaces::msg::ImuMotion>::SharedPtr motion_sub_;
    rclcpp::Subscription<robot_interfaces::msg::Lidar>::SharedPtr lidar_sub_;
    rclcpp::Subscription<robot_interfaces::msg::UltraSon>::SharedPtr ul_sub_;
    rclcpp::Publisher<robot_interfaces::msg::Sensors>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::sensor

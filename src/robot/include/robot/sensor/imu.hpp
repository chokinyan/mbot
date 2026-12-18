#pragma once

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/imu.hpp>

namespace robot::sensor {

class ImuNode : public rclcpp::Node {
  public:
    explicit ImuNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();
    void initI2C();
    
    rclcpp::Publisher<robot_interfaces::msg::Imu>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::sensor

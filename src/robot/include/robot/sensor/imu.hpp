#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace robot::sensor {

class ImuNode : public rclcpp::Node {
  public:
    explicit ImuNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::sensor
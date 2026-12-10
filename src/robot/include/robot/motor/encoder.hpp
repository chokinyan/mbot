#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace robot::motor {

class EncoderNode : public rclcpp::Node {
  public:
    explicit EncoderNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::motor
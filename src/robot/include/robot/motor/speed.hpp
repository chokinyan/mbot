#pragma once

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/motor_state.hpp>
#include <std_msgs/msg/string.hpp>

namespace robot::motor {

class SpeedNode : public rclcpp::Node {
  public:
    explicit SpeedNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();
    void on_message(const std_msgs::msg::String &msg);

    rclcpp::Publisher<robot_interfaces::msg::MotorState>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

} // namespace robot::motor
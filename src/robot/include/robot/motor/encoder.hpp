#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace robot::motor {

class EncoderNode : public rclcpp::Node {
  public:
    explicit EncoderNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    // void publish();
    void on_message(const std_msgs::msg::String &msg);

    // rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    // rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

} // namespace robot::motor
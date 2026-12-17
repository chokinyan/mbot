#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace robot::sensor {

class UltrasonNode : public rclcpp::Node {
  public:
    explicit UltrasonNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::sensor
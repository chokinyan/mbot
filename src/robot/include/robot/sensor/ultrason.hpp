#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>

namespace robot::sensor {

class UltrasonNode : public rclcpp::Node {
  public:
    explicit UltrasonNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();

    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::sensor
#pragma once

#include "robot/driver/mega_link.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/encoder.hpp>

namespace robot::motor {

// Publie les encodeurs reçus du Mega, un message par roue
class EncoderNode : public rclcpp::Node {
  public:
    explicit EncoderNode(std::shared_ptr<driver::MegaLink> link,
                         const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    void publish();

    std::shared_ptr<driver::MegaLink> link_;
    rclcpp::Publisher<robot_interfaces::msg::Encoder>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::motor

#pragma once

#include "robot/driver/mega_link.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/motor_state.hpp>

namespace robot::motor {

// Transmet au Mega la consigne : angle des 4 roues directrices
class AngularNode : public rclcpp::Node {
  public:
    explicit AngularNode(std::shared_ptr<driver::MegaLink> link,
                      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    std::shared_ptr<driver::MegaLink> link_;
    rclcpp::Subscription<robot_interfaces::msg::MotorState>::SharedPtr sub_;
};

} // namespace robot::motor

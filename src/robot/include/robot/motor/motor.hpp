#pragma once

#include "robot/driver/mega_link.hpp"
#include "robot/motor/kinematics.hpp"

#include <array>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/drive_cmd.hpp>
#include <robot_interfaces/msg/encoder.hpp>
#include <robot_interfaces/msg/motor_state.hpp>
#include <robot_interfaces/msg/motors.hpp>

namespace robot::motor {

// Traduit l'ordre du rover (motor_cmd) en consignes par roue (speed, angular),
// et résume les encodeurs pour main (motor).
class MotorNode : public rclcpp::Node {
  public:
    explicit MotorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    // Liaison avec le Mega, à donner à SpeedNode, AngularNode et EncoderNode
    std::shared_ptr<driver::MegaLink> link() const { return link_; }

  private:
    using Clock = std::chrono::steady_clock;

    void update();

    std::shared_ptr<driver::MegaLink> link_;
    double max_speed_ = 0;
    Drive command_;
    Clock::time_point command_time_{};
    WheelTargets targets_;
    std::array<robot_interfaces::msg::Encoder, WHEEL_COUNT> encoders_;
    std::array<Clock::time_point, WHEEL_COUNT> encoder_time_{};

    rclcpp::Subscription<robot_interfaces::msg::DriveCmd>::SharedPtr cmd_sub_;
    rclcpp::Subscription<robot_interfaces::msg::Encoder>::SharedPtr encoder_sub_;
    rclcpp::Publisher<robot_interfaces::msg::MotorState>::SharedPtr speed_pub_, angular_pub_;
    rclcpp::Publisher<robot_interfaces::msg::Motors>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot::motor

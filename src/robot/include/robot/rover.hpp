#pragma once

#include "robot/lift.hpp"

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/drive_cmd.hpp>
#include <robot_interfaces/msg/motors.hpp>
#include <robot_interfaces/msg/rover_state.hpp>
#include <robot_interfaces/msg/sensors.hpp>

namespace robot {

// Node « main » : décide. Reçoit les ordres (debug_cmd), les capteurs et l'état des moteurs,
// commande motor. C'est ici que viendra la conduite autonome.
class RoverNode : public rclcpp::Node {
  public:
    explicit RoverNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    using Clock = std::chrono::steady_clock;

    void update();

    robot_interfaces::msg::DriveCmd command_;
    robot_interfaces::msg::Sensors sensors_;
    robot_interfaces::msg::Motors motors_;
    bool stop_if_lifted_ = true, was_stopped_ = true;
    LiftDetector lift_;
    Clock::time_point command_time_{}, sensors_time_{}, motors_time_{};

    rclcpp::Subscription<robot_interfaces::msg::DriveCmd>::SharedPtr cmd_sub_;
    rclcpp::Subscription<robot_interfaces::msg::Sensors>::SharedPtr sensor_sub_;
    rclcpp::Subscription<robot_interfaces::msg::Motors>::SharedPtr motor_sub_;
    rclcpp::Publisher<robot_interfaces::msg::DriveCmd>::SharedPtr motor_pub_;
    rclcpp::Publisher<robot_interfaces::msg::RoverState>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace robot

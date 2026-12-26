/**
 * @file speed.cpp
 * @brief Nœud `speed`.
 */
#include "robot/motor/speed.hpp"
#include "robot/node.hpp"

namespace robot::motor {

SpeedNode::SpeedNode(std::shared_ptr<driver::MegaLink> link, const rclcpp::NodeOptions &options)
    : Node("speed", options), link_(std::move(link)) {
    sub_ = create_subscription<robot_interfaces::msg::MotorState>(
        robot::SPEED_TOPIC, 12, [this](const robot_interfaces::msg::MotorState &msg) {
            if (msg.ok)
                link_->setSpeed(msg.id_moteur, msg.speed);
        });
}

} // namespace robot::motor

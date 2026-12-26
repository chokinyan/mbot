/**
 * @file angular.cpp
 * @brief Nœud `angular`.
 */
#include "robot/motor/angular.hpp"
#include "robot/node.hpp"

namespace robot::motor {

AngularNode::AngularNode(std::shared_ptr<driver::MegaLink> link, const rclcpp::NodeOptions &options)
    : Node("angular", options), link_(std::move(link)) {
    sub_ = create_subscription<robot_interfaces::msg::MotorState>(
        robot::ANGULAR_TOPIC, 12, [this](const robot_interfaces::msg::MotorState &msg) {
            if (msg.ok)
                link_->setAngle(msg.id_moteur, msg.angle);
        });
}

} // namespace robot::motor

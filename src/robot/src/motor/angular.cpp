/**
 * @file angular.cpp
 * @brief Nœud `angular`.
 */
#include "robot/motor/angular.hpp"
#include "robot/motor/kinematics.hpp"
#include "robot/node.hpp"

#include <cmath>

namespace robot::motor {

AngularNode::AngularNode(std::shared_ptr<driver::MegaLink> link, const rclcpp::NodeOptions &options)
    : Node("angular", options), link_(std::move(link)) {
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
        robot::ANGULAR_TOPIC, 10, [this](const sensor_msgs::msg::JointState &msg) {
            // Un nom inconnu donne la roue 0, que MegaLink ignore
            for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i)
                link_->setAngle(wheelId(msg.name[i]), msg.position[i] * 180.0 / M_PI);
        });
}

} // namespace robot::motor

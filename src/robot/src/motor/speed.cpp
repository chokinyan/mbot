/**
 * @file speed.cpp
 * @brief Nœud `speed`.
 */
#include "robot/motor/speed.hpp"
#include "robot/motor/kinematics.hpp"
#include "robot/node.hpp"

namespace robot::motor {

SpeedNode::SpeedNode(std::shared_ptr<driver::MegaLink> link, const rclcpp::NodeOptions &options)
    : Node("speed", options), link_(std::move(link)) {
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
        robot::SPEED_TOPIC, 10, [this](const sensor_msgs::msg::JointState &msg) {
            // Un nom inconnu donne la roue 0, que MegaLink ignore
            for (size_t i = 0; i < msg.name.size() && i < msg.velocity.size(); ++i)
                link_->setSpeed(wheelId(msg.name[i]), msg.velocity[i] * WHEEL_RADIUS_M);
        });
}

} // namespace robot::motor

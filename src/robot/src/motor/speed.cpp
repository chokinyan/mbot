#include "robot/motor/speed.hpp"

using namespace std::chrono_literals;

namespace robot::motor {

SpeedNode::SpeedNode(const rclcpp::NodeOptions &options) : Node("motor", options) {
    pub_ = create_publisher<geometry_msgs::msg::Twist>("angular", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
}

void SpeedNode::publish() {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = 0.5;
    // à remplir avec la vraie mesure
    pub_->publish(msg);
}

} // namespace robot::motor
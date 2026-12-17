#include "robot/motor/speed.hpp"
#include "robot/node.hpp"

using namespace std::chrono_literals;

namespace robot::motor {

SpeedNode::SpeedNode(const rclcpp::NodeOptions &options) : Node("speed", options) {
    pub_ = create_publisher<std_msgs::msg::String>("speed", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
    sub_ = create_subscription<std_msgs::msg::String>(
        robot::MOTOR_CMD_TOPIC, 10, std::bind(&SpeedNode::on_message, this, std::placeholders::_1));
}

void SpeedNode::publish() {
    std_msgs::msg::String msg;
    msg.data = "0.5";
    // à remplir avec la vraie mesure
    pub_->publish(msg);
}

void SpeedNode::on_message(const std_msgs::msg::String &msg) {
    RCLCPP_INFO(get_logger(), "reçu : %s", msg.data.c_str());
}

} // namespace robot::motor
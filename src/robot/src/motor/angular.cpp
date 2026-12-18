#include "robot/motor/angular.hpp"
#include "robot/node.hpp"

using namespace std::chrono_literals;

namespace robot::motor {

AngularNode::AngularNode(const rclcpp::NodeOptions &options) : Node("angular", options) {
    pub_ = create_publisher<std_msgs::msg::String>("angular", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
    sub_ = create_subscription<std_msgs::msg::String>(
        robot::MOTOR_CMD_TOPIC, 10,
        std::bind(&AngularNode::on_message, this, std::placeholders::_1));
}

void AngularNode::publish() {
    std_msgs::msg::String msg;
    msg.data = "from angular";
    pub_->publish(msg);
}

void AngularNode::on_message(const std_msgs::msg::String &msg) {
    RCLCPP_INFO(get_logger(), "reçu : %s", msg.data.c_str());
}

} // namespace robot::motor
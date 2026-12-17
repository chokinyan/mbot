#include "robot/motor/encoder.hpp"
#include "robot/node.hpp"

using namespace std::chrono_literals;

namespace robot::motor {

EncoderNode::EncoderNode(const rclcpp::NodeOptions &options) : Node("encoder", options) {
    // pub_ = create_publisher<std_msgs::msg::String>("encoder", rclcpp::SensorDataQoS());
    // timer_ = create_wall_timer(20ms, [this]() { publish(); });
    sub_ = create_subscription<std_msgs::msg::String>(
        robot::MOTOR_CMD_TOPIC, 10, std::bind(&EncoderNode::on_message, this, std::placeholders::_1));
}

// void EncoderNode::publish() {
//     std_msgs::msg::String msg;
//     pub_->publish(msg);
// }

void EncoderNode::on_message(const std_msgs::msg::String &msg) {
    RCLCPP_INFO(get_logger(), "reçu : %s", msg.data.c_str());
}

} // namespace robot::motor
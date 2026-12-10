#include "robot/motor/encoder.hpp"

using namespace std::chrono_literals;

namespace robot::motor {

EncoderNode::EncoderNode(const rclcpp::NodeOptions &options) : Node("sensor", options) {
    pub_ = create_publisher<sensor_msgs::msg::JointState>("encoder", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
}

void EncoderNode::publish() {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";
    // à remplir avec la vraie mesure
    pub_->publish(msg);
}

} // namespace robot::sensor
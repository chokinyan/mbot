#include "robot/sensor/ultrason.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

UltrasonNode::UltrasonNode(const rclcpp::NodeOptions &options) : Node("ultrason", options) {
    pub_ = create_publisher<std_msgs::msg::String>("ultrason", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
}

void UltrasonNode::publish() {
    std_msgs::msg::String msg;
    pub_->publish(msg);
}

} // namespace robot::sensor
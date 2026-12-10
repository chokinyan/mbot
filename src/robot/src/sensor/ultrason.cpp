#include "robot/sensor/ultrason.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

UltrasonNode::UltrasonNode(const rclcpp::NodeOptions &options) : Node("sensor", options) {
    pub_ = create_publisher<sensor_msgs::msg::Range>("ultrason", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
}

void UltrasonNode::publish() {
    sensor_msgs::msg::Range msg;
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";
    // à remplir avec la vraie mesure
    pub_->publish(msg);
}

} // namespace robot::sensor
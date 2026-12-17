#include "robot/sensor/lidar.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

LidarNode::LidarNode(const rclcpp::NodeOptions &options) : Node("lidar", options) {
    pub_ = create_publisher<std_msgs::msg::String>("lidar", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
}

void LidarNode::publish() {
    std_msgs::msg::String msg;
    // à remplir avec la vraie mesure
    pub_->publish(msg);
}

} // namespace robot::sensor
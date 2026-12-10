#include "robot/sensor/lidar.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

LidarNode::LidarNode(const rclcpp::NodeOptions &options) : Node("sensor", options) {
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>("lidar", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
}

void LidarNode::publish() {
    sensor_msgs::msg::LaserScan msg;
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";
    // à remplir avec la vraie mesure
    pub_->publish(msg);
}

} // namespace robot::sensor
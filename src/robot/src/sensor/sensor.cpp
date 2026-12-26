/**
 * @file sensor.cpp
 * @brief Nœud `sensor`.
 */
#include "robot/sensor/sensor.hpp"
#include "robot/timing.hpp"

namespace robot::sensor {

SensorNode::SensorNode(const rclcpp::NodeOptions &options) : Node("sensor", options) {
    const auto qos = rclcpp::SensorDataQoS();
    imu_sub_ = create_subscription<robot_interfaces::msg::Imu>(
        robot::IMU_TOPIC, qos, [this](const robot_interfaces::msg::Imu &msg) { imu_.set(msg); });
    motion_sub_ = create_subscription<robot_interfaces::msg::ImuMotion>(
        robot::IMU_MOTION_TOPIC, qos,
        [this](const robot_interfaces::msg::ImuMotion &msg) { motion_.set(msg); });
    lidar_sub_ = create_subscription<robot_interfaces::msg::Lidar>(
        robot::LIDAR_TOPIC, qos, [this](const robot_interfaces::msg::Lidar &msg) {
            Obstacle nearest;
            for (size_t i = 0; i < msg.ranges_m.size(); ++i) {
                const float range = msg.ranges_m[i];
                if (range <= 0 || (nearest.distance_m > 0 && range >= nearest.distance_m))
                    continue;
                nearest = {range, static_cast<float>(i) * msg.angle_increment_deg};
            }
            obstacle_.set(nearest);
            lidar_ = msg;
        });
    ul_sub_ = create_subscription<robot_interfaces::msg::UltraSon>(
        robot::UL_TOPIC, qos, [this](const robot_interfaces::msg::UltraSon &msg) {
            if (msg.id >= 1 && msg.id <= ul_mm_.size())
                ul_mm_[msg.id - 1u].set(msg.distance);
        });
    pub_ = create_publisher<robot_interfaces::msg::Sensors>(robot::SENSOR_TOPIC, qos);
    timer_ = create_wall_timer(timing::PERIOD, [this]() { publish(); });
}

void SensorNode::publish() {
    const auto time = std::chrono::steady_clock::now();
    robot_interfaces::msg::Sensors out;
    out.header.stamp = now();
    out.imu_ok =
        imu_.fresh(time, timing::SENSOR_LIFETIME) && motion_.fresh(time, timing::SENSOR_LIFETIME);
    out.roll = imu_.value().roll;
    out.pitch = imu_.value().pitch;
    out.yaw = imu_.value().yaw;
    out.tilt_deg = motion_.value().tilt_deg;
    out.moving = motion_.value().moving;
    out.lidar_ok = obstacle_.fresh(time, timing::SENSOR_LIFETIME);
    out.lidar_nearest_m = obstacle_.value().distance_m;
    out.lidar_nearest_deg = obstacle_.value().direction_deg;
    out.lidar = lidar_;
    for (size_t i = 0; i < ul_mm_.size(); ++i) {
        out.ul_ok[i] = ul_mm_[i].fresh(time, timing::SENSOR_LIFETIME);
        out.ul_mm[i] = ul_mm_[i].value();
    }
    pub_->publish(out);
}

} // namespace robot::sensor

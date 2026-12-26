/**
 * @file sensor.cpp
 * @brief Nœud `sensor`.
 */
#include "robot/sensor/sensor.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

SensorNode::SensorNode(const rclcpp::NodeOptions &options) : Node("sensor", options) {
    const auto qos = rclcpp::SensorDataQoS();
    imu_sub_ = create_subscription<robot_interfaces::msg::Imu>(
        robot::IMU_TOPIC, qos, [this](const robot_interfaces::msg::Imu &msg) {
            imu_time_ = Clock::now();
            state_.roll = msg.roll;
            state_.pitch = msg.pitch;
            state_.yaw = msg.yaw;
        });
    motion_sub_ = create_subscription<robot_interfaces::msg::ImuMotion>(
        robot::IMU_MOTION_TOPIC, qos, [this](const robot_interfaces::msg::ImuMotion &msg) {
            state_.tilt_deg = msg.tilt_deg;
            state_.moving = msg.moving;
        });
    lidar_sub_ = create_subscription<robot_interfaces::msg::Lidar>(
        robot::LIDAR_TOPIC, qos, [this](const robot_interfaces::msg::Lidar &msg) {
            lidar_time_ = Clock::now();
            state_.lidar_nearest_m = 0;
            state_.lidar_nearest_deg = 0;
            for (size_t i = 0; i < msg.ranges_m.size(); ++i) { // garder l'obstacle le plus proche
                const float range = msg.ranges_m[i];
                if (range <= 0 || (state_.lidar_nearest_m > 0 && range >= state_.lidar_nearest_m))
                    continue;
                state_.lidar_nearest_m = range;
                state_.lidar_nearest_deg = static_cast<float>(i) * msg.angle_increment_deg;
            }
        });
    ul_sub_ = create_subscription<robot_interfaces::msg::UltraSon>(
        robot::UL_TOPIC, qos, [this](const robot_interfaces::msg::UltraSon &msg) {
            if (msg.id < 1 || msg.id > ULTRASON_NUMBERS)
                return;
            ul_time_[msg.id - 1u] = Clock::now();
            state_.ul_mm[msg.id - 1u] = msg.distance;
        });
    pub_ = create_publisher<robot_interfaces::msg::Sensors>(robot::SENSOR_TOPIC, qos);
    timer_ = create_wall_timer(50ms, [this]() { publish(); });
}

void SensorNode::publish() {
    const auto time = Clock::now();
    // Un capteur silencieux depuis 1 s est considéré absent
    const auto fresh = [time](Clock::time_point t) {
        return t != Clock::time_point{} && time - t < 1s;
    };
    state_.header.stamp = now();
    state_.imu_ok = fresh(imu_time_);
    state_.lidar_ok = fresh(lidar_time_);
    for (size_t i = 0; i < ul_time_.size(); ++i)
        state_.ul_ok[i] = fresh(ul_time_[i]);
    pub_->publish(state_);
}

} // namespace robot::sensor

/**
 * @file sensor.cpp
 * @brief Nœud `sensor`.
 */
#include "robot/sensor/sensor.hpp"
#include "robot/diagnostics.hpp"
#include "robot/driver/bno08x.hpp"
#include "robot/imu_math.hpp"
#include "robot/timing.hpp"

#include <cmath>
#include <string>

namespace robot::sensor {

SensorNode::SensorNode(const rclcpp::NodeOptions &options) : Node("sensor", options) {
    const auto qos = rclcpp::SensorDataQoS();
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        robot::IMU_TOPIC, qos, [this](const sensor_msgs::msg::Imu &msg) { imu_.set(msg); });
    imu2_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        robot::IMU2_TOPIC, qos, [this](const sensor_msgs::msg::Imu &msg) { imu2_.set(msg); });
    lidar_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        robot::LIDAR_TOPIC, qos, [this](const sensor_msgs::msg::LaserScan &msg) {
            Obstacle nearest;
            for (size_t i = 0; i < msg.ranges.size(); ++i) {
                const float range = msg.ranges[i];
                if (!(range >= msg.range_min && range < nearest.distance_m))
                    continue; // pas de mesure, ou plus loin
                const double angle = msg.angle_min + static_cast<double>(i) * msg.angle_increment;
                nearest = {range, static_cast<float>(angle * 180.0 / M_PI)};
            }
            obstacle_.set(nearest);
        });
    ul_sub_ = create_subscription<sensor_msgs::msg::Range>(
        robot::UL_TOPIC, qos, [this](const sensor_msgs::msg::Range &msg) {
            const size_t i = robot::ulIndex(msg.header.frame_id);
            if (i < ul_m_.size())
                ul_m_[i].set(msg.range);
        });
    pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(robot::SENSOR_TOPIC, qos);
    timer_ = create_wall_timer(timing::PERIOD, [this]() { publish(); });
}

diagnostic_msgs::msg::DiagnosticStatus
SensorNode::describe(const std::string &name, const Latest<sensor_msgs::msg::Imu> &imu) {
    const auto &q = imu.value().orientation;
    double roll, pitch, yaw;
    driver::quaternionToEuler(q.w, q.x, q.y, q.z, roll, pitch, yaw);
    constexpr double DEG = 180.0 / M_PI;
    return device(name, imu.fresh(std::chrono::steady_clock::now(), timing::SENSOR_LIFETIME),
                  {{"roll_deg", roll * DEG},
                   {"pitch_deg", pitch * DEG},
                   {"yaw_deg", yaw * DEG},
                   {"tilt_deg", tiltDegrees(q)}});
}

void SensorNode::publish() {
    const auto time = std::chrono::steady_clock::now();
    diagnostic_msgs::msg::DiagnosticArray out;
    out.header.stamp = now();

    out.status.push_back(describe(robot::IMU_TOPIC, imu_));
    if (count_publishers(robot::IMU2_TOPIC) > 0) // désactivée : ne pas la dire absente
        out.status.push_back(describe(robot::IMU2_TOPIC, imu2_));
    out.status.push_back(device("lidar", obstacle_.fresh(time, timing::SENSOR_LIFETIME),
                                {{"nearest_m", obstacle_.value().distance_m},
                                 {"nearest_deg", obstacle_.value().direction_deg}}));
    for (size_t i = 0; i < ul_m_.size(); ++i)
        out.status.push_back(device("ul" + std::to_string(i + 1),
                                    ul_m_[i].fresh(time, timing::SENSOR_LIFETIME),
                                    {{"range_m", ul_m_[i].value()}}));
    pub_->publish(out);
}

} // namespace robot::sensor

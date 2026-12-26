/**
 * @file lidar.cpp
 * @brief Nœud `lidar`.
 */
#include "robot/sensor/lidar.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <cmath>

#include <robot_common/params.hpp>

namespace robot::sensor {

namespace {
constexpr int BINS = 360; ///< Nombre de cases d'un tour : une par degré.
}

LidarNode::LidarNode(const rclcpp::NodeOptions &options) : Node("lidar", options) {
    using namespace robot_common;
    port_ = setting<std::string>(*this, "port", "/dev/ttyUSB0", "port série");
    baudrate_ = static_cast<unsigned>(
        integer(*this, "baudrate", 128000, 1200, 4000000, "vitesse du port, 128000 pour le X4"));
    angle_offset_deg_ = number(*this, "angle_offset_deg", 0, -360, 360,
                               "degrés, si le lidar n'est pas monté face à l'avant");
    warnUnknown(*this);
    pub_ =
        create_publisher<robot_interfaces::msg::Lidar>(robot::LIDAR_TOPIC, rclcpp::SensorDataQoS());
    worker_.start({[this] { return open(); }, [this] { return step(); }, [this] { sensor_.end(); },
                   nullptr,
                   [this](const std::string &what) {
                       RCLCPP_ERROR(get_logger(), "LIDAR, erreur inattendue : %s", what.c_str());
                   }});
}

bool LidarNode::open() {
    if (!sensor_.begin(port_, baudrate_)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "LIDAR absent : %s",
                             sensor_.error().c_str());
        return false;
    }
    RCLCPP_INFO(get_logger(), "LIDAR prêt (%s)", port_.c_str());
    return true;
}

bool LidarNode::step() {
    const std::chrono::duration<double> silence = timing::DEVICE_SILENCE;
    if (!sensor_.poll(50) || sensor_.secondsSincePacket() > silence.count()) {
        RCLCPP_ERROR(get_logger(), "LIDAR perdu, reconnexion");
        return false;
    }
    driver::LidarScan scan;
    if (sensor_.take(scan))
        publish(scan);
    return true;
}

void LidarNode::publish(const driver::LidarScan &scan) {
    robot_interfaces::msg::Lidar msg;
    msg.header.stamp = now();
    msg.header.frame_id = "laser_link";
    msg.angle_increment_deg = 360.0f / BINS;
    msg.scan_frequency_hz = scan.frequency_hz;
    msg.ranges_m.assign(BINS, 0.0f);
    for (const auto &point : scan.points) {
        // Case la plus proche, ramenée entre 0 et 359 même si l'angle est négatif
        const long degree = std::lround((point.angle_deg + angle_offset_deg_) * BINS / 360.0);
        float &range = msg.ranges_m[static_cast<size_t>(((degree % BINS) + BINS) % BINS)];
        if (range == 0.0f || point.distance_m < range) // on garde l'obstacle le plus proche
            range = point.distance_m;
    }
    pub_->publish(msg);
}

} // namespace robot::sensor

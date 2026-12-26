/**
 * @file lidar.cpp
 * @brief Nœud `lidar`.
 */
#include "robot/sensor/lidar.hpp"
#include "robot/node.hpp"

#include <cmath>

using namespace std::chrono_literals;

namespace robot::sensor {

namespace {
constexpr int BINS = 360; ///< Nombre de cases d'un tour : une par degré.
}

LidarNode::LidarNode(const rclcpp::NodeOptions &options) : Node("lidar", options) {
    declare_parameter("port", "/dev/ttyUSB0");
    declare_parameter("baudrate", 128000);
    declare_parameter("angle_offset_deg", 0.0); // si le lidar n'est pas monté face à l'avant
    pub_ = create_publisher<robot_interfaces::msg::Lidar>(robot::LIDAR_TOPIC,
                                                          rclcpp::SensorDataQoS());
    thread_ = std::thread([this]() { run(); });
}

LidarNode::~LidarNode() {
    stop_ = true;
    if (thread_.joinable())
        thread_.join();
}

void LidarNode::run() {
    const auto port = get_parameter("port").as_string();
    const auto baudrate = static_cast<unsigned>(get_parameter("baudrate").as_int());
    angle_offset_deg_ = get_parameter("angle_offset_deg").as_double();

    while (!stop_ && rclcpp::ok()) {
        if (!sensor_.begin(port, baudrate)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "LIDAR absent : %s",
                                 sensor_.error().c_str());
            // 2 s avant de réessayer, par petits morceaux pour pouvoir s'arrêter vite
            for (int i = 0; i < 20 && !stop_ && rclcpp::ok(); ++i)
                std::this_thread::sleep_for(100ms);
            continue;
        }
        RCLCPP_INFO(get_logger(), "LIDAR prêt (%s)", port.c_str());

        while (!stop_ && rclcpp::ok()) {
            if (!sensor_.poll(50) || sensor_.secondsSincePacket() > 2.0) {
                RCLCPP_ERROR(get_logger(), "LIDAR perdu, reconnexion");
                break;
            }
            driver::LidarScan scan;
            if (sensor_.take(scan))
                publish(scan);
        }
    }
    sensor_.end(); // arrête aussi le moteur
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

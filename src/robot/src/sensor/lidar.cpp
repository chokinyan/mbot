/**
 * @file lidar.cpp
 * @brief Nœud `lidar`.
 */
#include "robot/sensor/lidar.hpp"
#include "robot/driver/usb_ports.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <robot_common/params.hpp>

namespace robot::sensor {

namespace {
constexpr int BINS = 360; ///< Nombre de cases d'un tour : une par degré.
}

LidarNode::LidarNode(const rclcpp::NodeOptions &options) : Node("lidar", options) {
    using namespace robot_common;
    port_ = setting<std::string>(*this, "port", "auto", "port série, « auto » pour le chercher");
    baudrate_ = static_cast<unsigned>(
        integer(*this, "baudrate", 128000, 1200, 4000000, "vitesse du port, 128000 pour le X4"));
    angle_offset_deg_ = number(*this, "angle_offset_deg", 0, -360, 360,
                               "degrés, si le lidar n'est pas monté face à l'avant");
    geometry_msgs::msg::TransformStamped place;
    place.header.stamp = now();
    place.header.frame_id = robot::BASE_FRAME;
    place.child_frame_id = robot::LASER_FRAME;
    place.transform.translation.x = number(*this, "x", 0.115, -1, 1, "position vers l'avant, m");
    place.transform.translation.y = number(*this, "y", 0, -1, 1, "position vers la gauche, m");
    place.transform.translation.z = number(*this, "z", 0.353, 0, 2, "hauteur, m");
    warnUnknown(*this);
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(robot::LIDAR_TOPIC,
                                                         rclcpp::SensorDataQoS());
    // transient_local : un nœud lancé plus tard le reçoit aussi
    tf_pub_ = create_publisher<tf2_msgs::msg::TFMessage>("/tf_static",
                                                         rclcpp::QoS(1).transient_local());
    tf2_msgs::msg::TFMessage tf;
    tf.transforms.push_back(place);
    tf_pub_->publish(tf);
    worker_.start({[this] { return open(); }, [this] { return step(); }, [this] { sensor_.end(); },
                   nullptr,
                   [this](const std::string &what) {
                       RCLCPP_ERROR(get_logger(), "LIDAR, erreur inattendue : %s", what.c_str());
                   }});
}

bool LidarNode::open() {
    // Cherché à chaque fois : rebranché, le lidar peut avoir changé de nom
    const auto ports = port_ == "auto" ? driver::lidarPorts() : std::vector<std::string>{port_};
    std::string reason = "aucun port USB trouvé, est-il branché ?";
    for (const auto &port : ports) {
        if (worker_.stopping())
            return false;
        if (sensor_.begin(port, baudrate_)) {
            RCLCPP_INFO(get_logger(), "LIDAR prêt (%s)", port.c_str());
            return true;
        }
        reason = port + " : " + sensor_.error();
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "LIDAR absent : %s", reason.c_str());
    return false;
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
    sensor_msgs::msg::LaserScan msg;
    msg.header.stamp = now();
    msg.header.frame_id = robot::LASER_FRAME;
    msg.angle_min = 0;
    msg.angle_increment = static_cast<float>(2 * M_PI / BINS);
    msg.angle_max = msg.angle_increment * static_cast<float>(BINS - 1);
    msg.scan_time = scan.frequency_hz > 0 ? 1.0f / scan.frequency_hz : 0.0f;
    msg.range_min = 0.12f; // portée du X4
    msg.range_max = 10.0f;
    msg.ranges.assign(BINS, std::numeric_limits<float>::infinity());
    for (const auto &point : scan.points) {
        // Case la plus proche, ramenée entre 0 et 359 même si l'angle est négatif
        const long degree = std::lround((point.angle_deg + angle_offset_deg_) * BINS / 360.0);
        float &range = msg.ranges[static_cast<size_t>(((degree % BINS) + BINS) % BINS)];
        range = std::min(range, point.distance_m); // on garde l'obstacle le plus proche
    }
    pub_->publish(msg);
}

} // namespace robot::sensor

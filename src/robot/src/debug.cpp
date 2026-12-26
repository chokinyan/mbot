/**
 * @file debug.cpp
 * @brief Nœud `debug` : une fonction print() par type de message.
 */
#include "robot/debug.hpp"
#include "robot/driver/bno08x.hpp"
#include "robot/node.hpp"

#include <cmath>
#include <sstream>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace robot {

namespace {

/** @name Mise en texte des messages
 *  Une fonction print() par type. Pour un nouveau type : en ajouter une ici, puis un relay() dans
 * le constructeur de DebugNode.
 *  @{ */
/// @brief Écrit un ordre de déplacement. @param out sortie. @param in message.
void print(std::ostream &out, const geometry_msgs::msg::Twist &in) {
    out << "v=" << in.linear.x << " omega=" << in.angular.z;
}

/// @brief Écrit des roues : angle (rad) et vitesse (rad/s), s'ils sont donnés. @param out sortie.
/// @param in message.
void print(std::ostream &out, const sensor_msgs::msg::JointState &in) {
    for (size_t i = 0; i < in.name.size(); ++i) {
        out << in.name[i];
        if (i < in.position.size() && std::isfinite(in.position[i]))
            out << " pos=" << in.position[i];
        if (i < in.velocity.size() && std::isfinite(in.velocity[i]))
            out << " vit=" << in.velocity[i];
        out << "  ";
    }
}

/// @brief Écrit une mesure de l'IMU, angles en degrés. @param out sortie. @param in message.
void print(std::ostream &out, const sensor_msgs::msg::Imu &in) {
    double roll, pitch, yaw;
    driver::quaternionToEuler(in.orientation.w, in.orientation.x, in.orientation.y,
                              in.orientation.z, roll, pitch, yaw);
    constexpr double DEG = 180.0 / M_PI;
    out << "roll=" << roll * DEG << " pitch=" << pitch * DEG << " yaw=" << yaw * DEG
        << " gyro=" << in.angular_velocity.x << ' ' << in.angular_velocity.y << ' '
        << in.angular_velocity.z << " accel=" << in.linear_acceleration.x << ' '
        << in.linear_acceleration.y << ' ' << in.linear_acceleration.z;
}

/// @brief Écrit un tour de lidar : fréquence et nombre de mesures valides. @param out sortie.
/// @param in message.
void print(std::ostream &out, const sensor_msgs::msg::LaserScan &in) {
    int valid = 0;
    for (const float range : in.ranges)
        valid += std::isfinite(range);
    out << "freq=" << (in.scan_time > 0 ? 1.0f / in.scan_time : 0.0f) << " mesures=" << valid << '/'
        << in.ranges.size();
}

/// @brief Écrit une distance. @param out sortie. @param in message.
void print(std::ostream &out, const sensor_msgs::msg::Range &in) {
    out << in.header.frame_id << " distance=" << in.range << " m";
}

/// @brief Écrit un état : chaque élément, son message et ses valeurs. @param out sortie.
/// @param in message.
void print(std::ostream &out, const diagnostic_msgs::msg::DiagnosticArray &in) {
    for (const auto &status : in.status) {
        out << status.name << '=' << status.message;
        for (const auto &detail : status.values)
            out << ' ' << detail.key << '=' << detail.value;
        out << " | ";
    }
}

/// @brief Écrit un texte. @param out sortie. @param in message.
void print(std::ostream &out, const std_msgs::msg::String &in) { out << in.data; }

/// @brief Écrit un petit nombre. @param out sortie. @param in message.
void print(std::ostream &out, const std_msgs::msg::UInt8 &in) { out << int(in.data); }
/** @} */

} // namespace

template <typename MsgT> void DebugNode::relay(const std::string &topic) {
    // SensorDataQoS : reçoit les publishers « best effort » comme les « reliable »
    subs_.push_back(create_subscription<MsgT>(
        topic, rclcpp::SensorDataQoS().keep_last(12), [this, topic](const MsgT &in) {
            if (pub_->get_subscription_count() == 0)
                return; // personne n'écoute : pas de texte à fabriquer
            std::ostringstream text;
            text << topic << ": ";
            print(text, in);
            std_msgs::msg::String out;
            out.data = text.str();
            pub_->publish(out);
        }));
}

DebugNode::DebugNode(const rclcpp::NodeOptions &options) : Node("debug", options) {
    using sensor_msgs::msg::JointState;
    pub_ = create_publisher<std_msgs::msg::String>(DEBUG_TOPIC, 100);
    relay<diagnostic_msgs::msg::DiagnosticArray>(MAIN_TOPIC);
    relay<diagnostic_msgs::msg::DiagnosticArray>(SENSOR_TOPIC);
    relay<geometry_msgs::msg::Twist>(DEBUG_CMD_TOPIC);
    relay<geometry_msgs::msg::Twist>(MOTOR_CMD_TOPIC);
    relay<JointState>(MOTOR_TOPIC);
    relay<JointState>(SPEED_TOPIC);
    relay<JointState>(ANGULAR_TOPIC);
    relay<JointState>(ENCODER_TOPIC);
    for (const std::string imu : {IMU_TOPIC, IMU2_TOPIC}) {
        relay<sensor_msgs::msg::Imu>(imu);
        relay<std_msgs::msg::UInt8>(imu + IMU_ACCURACY_SUFFIX);
        relay<std_msgs::msg::String>(imu + IMU_EVENT_SUFFIX);
    }
    relay<sensor_msgs::msg::LaserScan>(LIDAR_TOPIC);
    relay<sensor_msgs::msg::Range>(UL_TOPIC);
}

} // namespace robot

/**
 * @file debug.cpp
 * @brief Nœud `debug` : une fonction print() par type de message.
 */
#include "robot/debug.hpp"
#include "robot/node.hpp"

#include <sstream>

#include <robot_interfaces/msg/drive_cmd.hpp>
#include <robot_interfaces/msg/encoder.hpp>
#include <robot_interfaces/msg/imu.hpp>
#include <robot_interfaces/msg/imu_event.hpp>
#include <robot_interfaces/msg/imu_motion.hpp>
#include <robot_interfaces/msg/lidar.hpp>
#include <robot_interfaces/msg/motor_state.hpp>
#include <robot_interfaces/msg/motors.hpp>
#include <robot_interfaces/msg/rover_state.hpp>
#include <robot_interfaces/msg/sensors.hpp>
#include <robot_interfaces/msg/ultra_son.hpp>

using namespace robot_interfaces;

namespace robot {

namespace {

/**
 * @brief Écrit un booléen en français.
 * @param ok valeur.
 * @return « oui » ou « non ».
 */
const char *yes(bool ok) { return ok ? "oui" : "non"; }

/** @name Mise en texte des messages
 *  Une fonction print() par type. Pour un nouveau type : en ajouter une ici, puis un relay() dans
 * le constructeur de DebugNode.
 *  @{ */
/// @brief Écrit un ordre de déplacement. @param out sortie. @param in message.
void print(std::ostream &out, const msg::DriveCmd &in) {
    out << "v=" << in.v << " omega=" << in.omega;
}

/// @brief Écrit la consigne d'une roue. @param out sortie. @param in message.
void print(std::ostream &out, const msg::MotorState &in) {
    out << "id=" << int(in.id_moteur) << " speed=" << in.speed << " angle=" << in.angle
        << " ok=" << yes(in.ok);
}

/// @brief Écrit la mesure d'une roue. @param out sortie. @param in message.
void print(std::ostream &out, const msg::Encoder &in) {
    out << "id=" << int(in.id_moteur) << " encoder=" << in.encoder << " speed=" << in.speed
        << " ok=" << yes(in.ok);
}

/// @brief Écrit le résumé des roues. @param out sortie. @param in message.
void print(std::ostream &out, const msg::Motors &in) {
    out << "ok=" << yes(in.ok) << " speed=";
    for (const float speed : in.speed)
        out << speed << ' ';
    out << "angle=";
    for (const float angle : in.angle)
        out << angle << ' ';
}

/// @brief Écrit une orientation. @param out sortie. @param in message.
void print(std::ostream &out, const msg::Imu &in) {
    out << "roll=" << in.roll << " pitch=" << in.pitch << " yaw=" << in.yaw
        << " calibration=" << int(in.calibration);
}

/// @brief Écrit un mouvement. @param out sortie. @param in message.
void print(std::ostream &out, const msg::ImuMotion &in) {
    out << "bouge=" << yes(in.moving) << " penche=" << in.tilt_deg << " gyro=" << in.gyro[0] << ' '
        << in.gyro[1] << ' ' << in.gyro[2] << " accel=" << in.accel[0] << ' ' << in.accel[1] << ' '
        << in.accel[2] << " stabilite=" << int(in.stability);
}

/// @brief Écrit une détection. @param out sortie. @param in message.
void print(std::ostream &out, const msg::ImuEvent &in) { out << in.text; }

/// @brief Écrit un tour de lidar : fréquence et nombre de mesures valides. @param out sortie.
/// @param in message.
void print(std::ostream &out, const msg::Lidar &in) {
    int valid = 0;
    for (const float range : in.ranges_m)
        valid += range > 0;
    out << "freq=" << in.scan_frequency_hz << " mesures=" << valid << '/' << in.ranges_m.size();
}

/// @brief Écrit une distance. @param out sortie. @param in message.
void print(std::ostream &out, const msg::UltraSon &in) {
    out << "id=" << int(in.id) << " distance=" << in.distance << " mm";
}

/// @brief Écrit le résumé des capteurs. @param out sortie. @param in message.
void print(std::ostream &out, const msg::Sensors &in) {
    out << "imu=" << yes(in.imu_ok) << " yaw=" << in.yaw << " penche=" << in.tilt_deg
        << " bouge=" << yes(in.moving) << " lidar=" << yes(in.lidar_ok)
        << " proche=" << in.lidar_nearest_m << " m a " << in.lidar_nearest_deg << " deg ul=";
    for (size_t i = 0; i < in.ul_mm.size(); ++i)
        out << (in.ul_ok[i] ? std::to_string(in.ul_mm[i]) : "absent") << ' ';
}

/// @brief Écrit l'état général. @param out sortie. @param in message.
void print(std::ostream &out, const msg::RoverState &in) {
    out << "imu=" << yes(in.imu_ok) << " lidar=" << yes(in.lidar_ok) << " ul=" << yes(in.ul_ok)
        << " mega=" << yes(in.mega_ok) << " porte=" << yes(in.lifted)
        << " renverse=" << yes(in.tipped) << " bloque=" << yes(in.blocked) << " libre=" << in.free_m
        << " v=" << in.v << " omega=" << in.omega;
}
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
    pub_ = create_publisher<std_msgs::msg::String>(DEBUG_TOPIC, 100);
    relay<msg::RoverState>(MAIN_TOPIC);
    relay<msg::DriveCmd>(DEBUG_CMD_TOPIC);
    relay<msg::DriveCmd>(MOTOR_CMD_TOPIC);
    relay<msg::Motors>(MOTOR_TOPIC);
    relay<msg::MotorState>(SPEED_TOPIC);
    relay<msg::MotorState>(ANGULAR_TOPIC);
    relay<msg::Encoder>(ENCODER_TOPIC);
    relay<msg::Sensors>(SENSOR_TOPIC);
    relay<msg::Imu>(IMU_TOPIC);
    relay<msg::ImuMotion>(IMU_MOTION_TOPIC);
    relay<msg::ImuEvent>(IMU_EVENT_TOPIC);
    relay<msg::Lidar>(LIDAR_TOPIC);
    relay<msg::UltraSon>(UL_TOPIC);
}

} // namespace robot

/**
 * @file mapping_bridge.cpp
 * @brief Pont entre les types du rover et ceux que slam_toolbox exige.
 */
#include "robot_mapping/odometry.hpp"

#include <limits>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_common/params.hpp>
#include <robot_interfaces/msg/imu.hpp>
#include <robot_interfaces/msg/lidar.hpp>
#include <robot_interfaces/msg/motors.hpp>
#include <robot_interfaces/msg/rover_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

using robot_interfaces::msg::Imu;
using robot_interfaces::msg::Lidar;
using robot_interfaces::msg::Motors;
using robot_interfaces::msg::RoverState;

namespace {

constexpr double DEG = M_PI / 180.0;  ///< Un degré, en radians.
constexpr double IMU_TIMEOUT_S = 0.5; ///< Au-delà, l'IMU est considérée muette.
constexpr size_t MIDDLE_RIGHT = 1;    ///< Case de la roue du milieu droite (ID 2).
constexpr size_t MIDDLE_LEFT = 4;     ///< Case de la roue du milieu gauche (ID 5).

/**
 * @brief Quaternion d'une rotation à plat.
 * @param yaw cap, en radians.
 * @return le quaternion.
 */
geometry_msgs::msg::Quaternion fromYaw(double yaw) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(yaw / 2);
    q.w = std::cos(yaw / 2);
    return q;
}

} // namespace

/**
 * @brief Nœud `mapping_bridge` : donne à slam_toolbox ce dont il a besoin.
 *
 * | Entrée | Sortie |
 * |---|---|
 * | `/lidar` | `/scan` (`sensor_msgs/LaserScan`) |
 * | `/motor` et `/imu` | `/odom`, et la transformation `odom` -> `base_link` |
 * | `/main` | rien : met la carte en pause pendant que le rover est porté |
 *
 * Paramètres (cartographie.yaml) : `lidar_x`, `lidar_y`, `lidar_z`, `max_tilt_deg`,
 * `pause_if_lifted`.
 *
 * @see doc/CARTOGRAPHIE.md
 */
class MappingBridge : public rclcpp::Node {
  public:
    /// @brief Construit le nœud : paramètres et topics.
    MappingBridge() : Node("mapping_bridge") {
        using namespace robot_common;
        max_tilt_deg_ = number(*this, "max_tilt_deg", 10, 0, 180, "inclinaison maximale, degrés");
        pause_if_lifted_ =
            setting(*this, "pause_if_lifted", true, "pause quand le rover est porté");
        warnUnknown(*this);

        const auto qos = rclcpp::SensorDataQoS();
        scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", qos);
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        imu_sub_ = create_subscription<Imu>("imu", qos, [this](const Imu &msg) { onImu(msg); });
        motor_sub_ =
            create_subscription<Motors>("motor", qos, [this](const Motors &msg) { onMotor(msg); });
        state_sub_ = create_subscription<RoverState>(
            "main", qos, [this](const RoverState &msg) { lifted_ = msg.lifted; });
        lidar_sub_ =
            create_subscription<Lidar>("lidar", qos, [this](const Lidar &msg) { onLidar(msg); });
    }

  private:
    /// @brief Met à jour le cap et l'inclinaison. @param msg orientation reçue.
    void onImu(const Imu &msg) {
        imu_time_ = now();
        tilt_deg_ = std::max(std::abs(msg.roll), std::abs(msg.pitch));
        odometry_.imuYaw(msg.yaw * DEG, msg.yaw_reference);
    }

    /**
     * @brief Avance la position et la publie, même sans encodeurs : slam_toolbox l'attend.
     * @param msg résumé des roues.
     */
    void onMotor(const Motors &msg) {
        const rclcpp::Time stamp = msg.header.stamp;
        if (imu_time_.nanoseconds() != 0 && (now() - imu_time_).seconds() > IMU_TIMEOUT_S) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                                 "IMU muette : cap estimé par les roues");
            odometry_.imuLost();
            tilt_deg_ = 0;
        }
        const double dt = last_motor_.nanoseconds() ? (stamp - last_motor_).seconds() : 0.0;
        last_motor_ = stamp;
        const double left = msg.speed[MIDDLE_LEFT], right = msg.speed[MIDDLE_RIGHT];
        if (!msg.ok)
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 30000,
                "Pas d'encodeurs : la carte ne marche que lancée avec roues:=false");
        else if (dt > 0 && dt < 0.5)
            odometry_.wheels(left, right, dt);

        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = "odom";
        tf.child_frame_id = "base_link";
        tf.transform.translation.x = odometry_.x();
        tf.transform.translation.y = odometry_.y();
        tf.transform.rotation = fromYaw(odometry_.yaw());
        tf_.sendTransform(tf);

        nav_msgs::msg::Odometry odom;
        odom.header = tf.header;
        odom.child_frame_id = tf.child_frame_id;
        odom.pose.pose.position.x = odometry_.x();
        odom.pose.pose.position.y = odometry_.y();
        odom.pose.pose.orientation = tf.transform.rotation;
        odom.twist.twist.linear.x = msg.ok ? (left + right) / 2.0 : 0.0;
        odom_pub_->publish(odom);
    }

    /// @brief Annonce une fois où est le lidar sur le rover. @param msg tour, qui contient sa
    /// position.
    void sendLaserPosition(const Lidar &msg) {
        geometry_msgs::msg::TransformStamped laser;
        laser.header.stamp = msg.header.stamp;
        laser.header.frame_id = "base_link";
        laser.child_frame_id = "laser_link";
        laser.transform.translation.x = msg.x;
        laser.transform.translation.y = msg.y;
        laser.transform.translation.z = msg.z;
        laser.transform.rotation.w = 1.0; // l'orientation se règle avec angle_offset_deg du lidar
        static_tf_.sendTransform(laser);
    }

    /**
     * @brief Convertit un tour en LaserScan. L'ignore si le rover est penché ou porté.
     * @param msg tour reçu.
     */
    void onLidar(const Lidar &msg) {
        if (tilt_deg_ > max_tilt_deg_) { // le lidar viserait le sol ou le plafond
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Rover penché de %.0f degrés : tour de lidar ignoré", tilt_deg_);
            return;
        }
        if (pause_if_lifted_ && lifted_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Rover porté : carte en pause, le reposer au même endroit");
            return;
        }
        if (msg.ranges_m.empty())
            return;
        if (!laser_sent_) {
            laser_sent_ = true;
            sendLaserPosition(msg);
        }
        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = msg.header.stamp;
        scan.header.frame_id = "laser_link";
        scan.angle_increment = static_cast<float>(msg.angle_increment_deg * DEG);
        scan.angle_min = 0;
        scan.angle_max = scan.angle_increment * static_cast<float>(msg.ranges_m.size() - 1);
        scan.scan_time = msg.scan_frequency_hz > 0 ? 1.0f / msg.scan_frequency_hz : 0.0f;
        scan.range_min = 0.12f;
        scan.range_max = 10.0f;
        scan.ranges = msg.ranges_m;
        for (float &range : scan.ranges)
            if (range <= 0)
                range = std::numeric_limits<float>::infinity(); // 0 = pas de mesure chez nous
        scan_pub_->publish(scan);
    }

    robot_mapping::Odometry odometry_; ///< Position estimée.
    double max_tilt_deg_ = 0;          ///< Inclinaison au-delà de laquelle un tour est ignoré.
    double tilt_deg_ = 0;              ///< Inclinaison actuelle.
    bool pause_if_lifted_ = true;      ///< Paramètre du même nom.
    bool lifted_ = false;              ///< Le rover est porté.
    bool laser_sent_ = false;          ///< sendLaserPosition() déjà fait.
    rclcpp::Time imu_time_{0, 0, RCL_ROS_TIME};   ///< Dernier `imu` ; 0 = jamais reçu.
    rclcpp::Time last_motor_{0, 0, RCL_ROS_TIME}; ///< Dernier `motor` ; 0 = jamais reçu.

    tf2_ros::TransformBroadcaster tf_{*this};              ///< Transformation odom -> base_link.
    tf2_ros::StaticTransformBroadcaster static_tf_{*this}; ///< Position fixe du lidar.
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_; ///< Sortie `scan`.
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;     ///< Sortie `odom`.
    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;                       ///< Entrée `imu`.
    rclcpp::Subscription<Motors>::SharedPtr motor_sub_;                  ///< Entrée `motor`.
    rclcpp::Subscription<RoverState>::SharedPtr state_sub_;              ///< Entrée `main`.
    rclcpp::Subscription<Lidar>::SharedPtr lidar_sub_;                   ///< Entrée `lidar`.
};

/**
 * @brief Lance le nœud mapping_bridge.
 * @param argc nombre d'arguments.
 * @param argv arguments.
 * @return 0 après un arrêt normal, 1 après une erreur.
 */
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<MappingBridge>());
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("mapping_bridge"), "Arrêt du programme : %s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}

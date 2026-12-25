// Pont entre les types du rover et ceux que slam_toolbox exige :
//   /lidar         -> /scan (sensor_msgs/LaserScan)
//   /motor + /imu  -> /odom et la transformation odom -> base_link
//   /main          -> pause pendant que le rover est porté
// Les types standards de ROS restent dans ce package.
#include "robot_mapping/odometry.hpp"

#include <limits>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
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

constexpr double DEG = M_PI / 180.0;
constexpr double IMU_TIMEOUT_S = 0.5;
constexpr size_t MIDDLE_RIGHT = 1, MIDDLE_LEFT = 4; // ID 2 et 5

geometry_msgs::msg::Quaternion fromYaw(double yaw) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(yaw / 2);
    q.w = std::cos(yaw / 2);
    return q;
}

} // namespace

class MappingBridge : public rclcpp::Node {
  public:
    MappingBridge() : Node("mapping_bridge") {
        max_tilt_deg_ = declare_parameter("max_tilt_deg", 10.0);
        pause_if_lifted_ = declare_parameter("pause_if_lifted", true);

        geometry_msgs::msg::TransformStamped laser; // position du lidar sur le rover
        laser.header.stamp = now();
        laser.header.frame_id = "base_link";
        laser.child_frame_id = "laser_link";
        laser.transform.translation.x = declare_parameter("lidar_x", 0.115);
        laser.transform.translation.y = declare_parameter("lidar_y", 0.0);
        laser.transform.translation.z = declare_parameter("lidar_z", 0.353);
        laser.transform.rotation.w = 1.0; // l'orientation se règle avec angle_offset_deg du lidar
        static_tf_.sendTransform(laser);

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
    void onImu(const Imu &msg) {
        imu_time_ = now();
        tilt_deg_ = std::max(std::abs(msg.roll), std::abs(msg.pitch));
        odometry_.imuYaw(msg.yaw * DEG);
    }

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
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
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

    robot_mapping::Odometry odometry_;
    double max_tilt_deg_ = 0, tilt_deg_ = 0;
    bool pause_if_lifted_ = true, lifted_ = false;
    rclcpp::Time imu_time_{0, 0, RCL_ROS_TIME}, last_motor_{0, 0, RCL_ROS_TIME};

    tf2_ros::TransformBroadcaster tf_{*this};
    tf2_ros::StaticTransformBroadcaster static_tf_{*this};
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<Motors>::SharedPtr motor_sub_;
    rclcpp::Subscription<RoverState>::SharedPtr state_sub_;
    rclcpp::Subscription<Lidar>::SharedPtr lidar_sub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MappingBridge>());
    rclcpp::shutdown();
    return 0;
}

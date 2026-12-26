/**
 * @file rover.cpp
 * @brief Nœud `main` : choix de l'ordre envoyé aux moteurs.
 */
#include "robot/rover.hpp"
#include "robot/node.hpp"

#include <algorithm>

using namespace std::chrono_literals;

namespace robot {

RoverNode::RoverNode(const rclcpp::NodeOptions &options) : Node("main", options) {
    stop_if_lifted_ = declare_parameter("stop_if_lifted", true);
    lift_ = LiftDetector(declare_parameter("tipped_deg", 45.0));
    cmd_sub_ = create_subscription<robot_interfaces::msg::DriveCmd>(
        DEBUG_CMD_TOPIC, 10, [this](const robot_interfaces::msg::DriveCmd &msg) {
            command_ = msg;
            command_time_ = Clock::now();
        });
    sensor_sub_ = create_subscription<robot_interfaces::msg::Sensors>(
        SENSOR_TOPIC, rclcpp::SensorDataQoS(), [this](const robot_interfaces::msg::Sensors &msg) {
            sensors_ = msg;
            sensors_time_ = Clock::now();
        });
    motor_sub_ = create_subscription<robot_interfaces::msg::Motors>(
        MOTOR_TOPIC, rclcpp::SensorDataQoS(), [this](const robot_interfaces::msg::Motors &msg) {
            motors_ = msg;
            motors_time_ = Clock::now();
        });
    motor_pub_ = create_publisher<robot_interfaces::msg::DriveCmd>(MOTOR_CMD_TOPIC, 10);
    state_pub_ = create_publisher<robot_interfaces::msg::RoverState>(MAIN_TOPIC,
                                                                     rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(50ms, [this]() { update(); });
}

void RoverNode::update() {
    const auto time = Clock::now();
    // Une information de plus de 0,5 s ne compte plus
    const auto fresh = [time](Clock::time_point t) {
        return t != Clock::time_point{} && time - t < 500ms;
    };

    const bool sensors = fresh(sensors_time_);
    const bool imu = sensors && sensors_.imu_ok; // IMU muette : ni porté ni renversé
    lift_.update(time, imu && sensors_.moving, imu ? sensors_.tilt_deg : 0.0, was_stopped_);

    robot_interfaces::msg::DriveCmd order; // zéro : arrêt
    if (fresh(command_time_))
        order = command_;
    if (stop_if_lifted_ && lift_.lifted()) {
        if (order.v != 0 || order.omega != 0)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Rover %s (penché de %.0f degrés) : ordre ignoré "
                                 "(réglage stop_if_lifted)",
                                 lift_.tipped() ? "renversé" : "porté", sensors_.tilt_deg);
        order = robot_interfaces::msg::DriveCmd();
    }
    was_stopped_ = order.v == 0 && order.omega == 0;
    order.header.stamp = now();
    motor_pub_->publish(order);

    robot_interfaces::msg::RoverState state;
    state.header.stamp = order.header.stamp;
    state.imu_ok = imu;
    state.lidar_ok = sensors && sensors_.lidar_ok;
    state.ul_ok = sensors && std::all_of(sensors_.ul_ok.begin(), sensors_.ul_ok.end(),
                                         [](bool ok) { return ok; });
    state.mega_ok = fresh(motors_time_) && motors_.ok;
    state.lifted = lift_.lifted();
    state.tipped = lift_.tipped();
    state.v = order.v;
    state.omega = order.omega;
    state_pub_->publish(state);
}

} // namespace robot

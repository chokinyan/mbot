/**
 * @file rover.cpp
 * @brief Nœud `main` : choix de l'ordre envoyé aux moteurs.
 */
#include "robot/rover.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <algorithm>

#include <robot_common/params.hpp>

namespace robot {

RoverNode::RoverNode(const rclcpp::NodeOptions &options) : Node("main", options) {
    stop_if_lifted_ = robot_common::setting(*this, "stop_if_lifted", true,
                                            "ignorer les ordres quand le rover est porté");
    lift_ = LiftDetector(robot_common::number(*this, "tipped_deg", 45, 10, 180,
                                              "inclinaison du rover renversé, degrés"));
    robot_common::warnUnknown(*this);
    cmd_sub_ = create_subscription<robot_interfaces::msg::DriveCmd>(
        DEBUG_CMD_TOPIC, 10,
        [this](const robot_interfaces::msg::DriveCmd &msg) { command_.set(msg); });
    sensor_sub_ = create_subscription<robot_interfaces::msg::Sensors>(
        SENSOR_TOPIC, rclcpp::SensorDataQoS(),
        [this](const robot_interfaces::msg::Sensors &msg) { sensors_.set(msg); });
    motor_sub_ = create_subscription<robot_interfaces::msg::Motors>(
        MOTOR_TOPIC, rclcpp::SensorDataQoS(),
        [this](const robot_interfaces::msg::Motors &msg) { motors_.set(msg); });
    motor_pub_ = create_publisher<robot_interfaces::msg::DriveCmd>(MOTOR_CMD_TOPIC, 10);
    state_pub_ =
        create_publisher<robot_interfaces::msg::RoverState>(MAIN_TOPIC, rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(timing::PERIOD, [this]() { update(); });
}

void RoverNode::update() {
    const auto time = std::chrono::steady_clock::now();
    const auto &sensors = sensors_.value();
    const bool sensors_ok = sensors_.fresh(time, timing::ORDER_LIFETIME);
    const bool imu_ok = sensors_ok && sensors.imu_ok; // IMU muette : ni porté ni renversé
    lift_.update(time, imu_ok && sensors.moving, imu_ok ? sensors.tilt_deg : 0.0, was_stopped_);

    robot_interfaces::msg::DriveCmd order; // zéro : arrêt
    if (command_.fresh(time, timing::ORDER_LIFETIME))
        order = command_.value();
    if (stop_if_lifted_ && lift_.lifted()) {
        if (order.v != 0 || order.omega != 0)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Rover %s (penché de %.0f degrés) : ordre ignoré "
                                 "(réglage stop_if_lifted)",
                                 lift_.tipped() ? "renversé" : "porté", sensors.tilt_deg);
        order = robot_interfaces::msg::DriveCmd();
    }
    was_stopped_ = order.v == 0 && order.omega == 0;
    order.header.stamp = now();
    motor_pub_->publish(order);

    robot_interfaces::msg::RoverState state;
    state.header.stamp = order.header.stamp;
    state.imu_ok = imu_ok;
    state.lidar_ok = sensors_ok && sensors.lidar_ok;
    state.ul_ok = sensors_ok && std::all_of(sensors.ul_ok.begin(), sensors.ul_ok.end(),
                                            [](bool ok) { return ok; });
    state.mega_ok = motors_.fresh(time, timing::ORDER_LIFETIME) && motors_.value().ok;
    state.lifted = lift_.lifted();
    state.tipped = lift_.tipped();
    state.v = order.v;
    state.omega = order.omega;
    state_pub_->publish(state);
}

} // namespace robot

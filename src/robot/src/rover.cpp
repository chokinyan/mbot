#include "robot/rover.hpp"
#include "robot/node.hpp"

#include <algorithm>

using namespace std::chrono_literals;

namespace robot {

RoverNode::RoverNode(const rclcpp::NodeOptions &options) : Node("main", options) {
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
    const auto fresh = [time](Clock::time_point t) {
        return t != Clock::time_point{} && time - t < 500ms;
    };

    robot_interfaces::msg::DriveCmd order; // zéro : arrêt
    if (fresh(command_time_))
        order = command_;
    order.header.stamp = now();
    motor_pub_->publish(order);

    const bool sensors = fresh(sensors_time_);
    robot_interfaces::msg::RoverState state;
    state.header.stamp = order.header.stamp;
    state.imu_ok = sensors && sensors_.imu_ok;
    state.lidar_ok = sensors && sensors_.lidar_ok;
    state.ul_ok = sensors && std::all_of(sensors_.ul_ok.begin(), sensors_.ul_ok.end(),
                                         [](bool ok) { return ok; });
    state.mega_ok = fresh(motors_time_) && motors_.ok;
    state.v = order.v;
    state.omega = order.omega;
    state_pub_->publish(state);
}

} // namespace robot

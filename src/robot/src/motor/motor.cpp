/**
 * @file motor.cpp
 * @brief Nœud `motor`.
 */
#include "robot/motor/motor.hpp"
#include "robot/node.hpp"

#include <stdexcept>

using namespace std::chrono_literals;

namespace robot::motor {

MotorNode::MotorNode(const rclcpp::NodeOptions &options) : Node("motor", options) {
    declare_parameter("port", "/dev/ttyAMA0");
    declare_parameter("baudrate", 115200);
    declare_parameter("servo_ids", std::vector<int64_t>{1, 3, 4, 6}); // roues de S1 à S4
    declare_parameter("max_speed", 0.3);                              // m/s

    const auto ids = get_parameter("servo_ids").as_integer_array();
    std::array<int, 4> servo_ids{};
    if (ids.size() != servo_ids.size())
        throw std::invalid_argument("motor : il faut 4 valeurs dans servo_ids");
    for (size_t i = 0; i < ids.size(); ++i) {
        if (ids[i] < 1 || ids[i] > WHEEL_COUNT || !WHEELS[static_cast<size_t>(ids[i] - 1)].steerable)
            throw std::invalid_argument("motor : servo_ids n'accepte que les ID 1, 3, 4 et 6");
        servo_ids[i] = static_cast<int>(ids[i]);
    }
    max_speed_ = std::abs(get_parameter("max_speed").as_double());
    link_ = std::make_shared<driver::MegaLink>(
        get_parameter("port").as_string(),
        static_cast<unsigned>(get_parameter("baudrate").as_int()), servo_ids);

    cmd_sub_ = create_subscription<robot_interfaces::msg::DriveCmd>(
        robot::MOTOR_CMD_TOPIC, 10, [this](const robot_interfaces::msg::DriveCmd &msg) {
            command_ = limit({msg.v, msg.omega}, max_speed_);
            command_time_ = Clock::now();
        });
    encoder_sub_ = create_subscription<robot_interfaces::msg::Encoder>(
        robot::ENCODER_TOPIC, rclcpp::SensorDataQoS().keep_last(2 * WHEEL_COUNT),
        [this](const robot_interfaces::msg::Encoder &msg) {
            if (msg.id_moteur < 1 || msg.id_moteur > WHEEL_COUNT)
                return;
            const auto i = static_cast<size_t>(msg.id_moteur - 1);
            encoders_[i] = msg;
            encoder_time_[i] = Clock::now();
        });
    speed_pub_ = create_publisher<robot_interfaces::msg::MotorState>(robot::SPEED_TOPIC, 12);
    angular_pub_ = create_publisher<robot_interfaces::msg::MotorState>(robot::ANGULAR_TOPIC, 12);
    state_pub_ = create_publisher<robot_interfaces::msg::Motors>(robot::MOTOR_TOPIC,
                                                                 rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(50ms, [this]() { update(); });
}

void MotorNode::update() {
    const auto time = Clock::now();
    if (command_time_ != Clock::time_point{} && time - command_time_ < 500ms) {
        // À l'arrêt, les roues restent braquées comme elles étaient
        const auto targets = wheelTargets(command_);
        targets_.speed = targets.speed;
        if (command_.v != 0)
            targets_.angle_deg = targets.angle_deg;
    } else {
        targets_.speed.fill(0); // plus d'ordre : arrêt
    }

    robot_interfaces::msg::Motors state;
    state.header.stamp = now();
    state.ok = true;
    for (size_t i = 0; i < WHEELS.size(); ++i) {
        robot_interfaces::msg::MotorState wheel;
        wheel.header.stamp = state.header.stamp;
        wheel.id_moteur = static_cast<int8_t>(WHEELS[i].id);
        wheel.ok = true;
        wheel.speed = static_cast<float>(targets_.speed[i]);
        speed_pub_->publish(wheel);
        if (WHEELS[i].steerable) {
            wheel.speed = 0;
            wheel.angle = static_cast<float>(targets_.angle_deg[i]);
            angular_pub_->publish(wheel);
        }
        state.ok = state.ok && encoders_[i].ok && time - encoder_time_[i] < 500ms;
        state.speed[i] = encoders_[i].speed;
        state.encoder[i] = encoders_[i].encoder;
        state.angle[i] = static_cast<float>(targets_.angle_deg[i]);
    }
    state_pub_->publish(state);
}

} // namespace robot::motor

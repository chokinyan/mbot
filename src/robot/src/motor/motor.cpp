/**
 * @file motor.cpp
 * @brief Nœud `motor`.
 */
#include "robot/motor/motor.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <algorithm>

#include <robot_common/params.hpp>

namespace robot::motor {

// Ce que le driver du Mega et la géométrie du rover doivent avoir en commun
static_assert(WHEEL_COUNT == driver::MegaLink::WHEELS);
static_assert(MAX_STEER_DEG <= driver::MegaLink::MAX_ANGLE_DEG);
static_assert(3 * timing::PERIOD <= driver::MegaLink::COMMAND_LIFETIME,
              "une consigne doit survivre à quelques messages perdus");

MotorNode::MotorNode(const rclcpp::NodeOptions &options) : Node("motor", options) {
    using namespace robot_common;
    const auto port = setting<std::string>(*this, "port", "/dev/ttyAMA0", "port série du Mega");
    const int baudrate = integer(*this, "baudrate", 115200, 9600, 115200, "vitesse du port");
    const auto ids = setting<std::vector<int64_t>>(*this, "servo_ids", {1, 3, 4, 6},
                                                   "ID de la roue braquée par S1, S2, S3, S4");
    max_speed_ = number(*this, "max_speed", 0.3, 0, 2, "vitesse maximale, m/s");
    warnUnknown(*this);

    std::array<int, 4> servo_ids{};
    if (ids.size() != servo_ids.size())
        throw ConfigError("motor : il faut 4 valeurs dans « servo_ids »");
    for (size_t i = 0; i < ids.size(); ++i) {
        const auto id = ids[i];
        if (id < 1 || id > WHEEL_COUNT || !WHEELS[static_cast<size_t>(id - 1)].steerable)
            throw ConfigError("motor : « servo_ids » n'accepte que les ID 1, 3, 4 et 6");
        if (std::count(ids.begin(), ids.end(), id) > 1)
            throw ConfigError("motor : « servo_ids » contient deux fois la roue " +
                              std::to_string(id));
        servo_ids[i] = static_cast<int>(id);
    }
    link_ = std::make_shared<driver::MegaLink>(port, static_cast<unsigned>(baudrate), servo_ids);

    cmd_sub_ = create_subscription<robot_interfaces::msg::DriveCmd>(
        robot::MOTOR_CMD_TOPIC, 10, [this](const robot_interfaces::msg::DriveCmd &msg) {
            command_.set(limit({msg.v, msg.omega}, max_speed_));
        });
    encoder_sub_ = create_subscription<robot_interfaces::msg::Encoder>(
        robot::ENCODER_TOPIC, rclcpp::SensorDataQoS().keep_last(2 * WHEEL_COUNT),
        [this](const robot_interfaces::msg::Encoder &msg) {
            if (msg.id_moteur < 1 || msg.id_moteur > WHEEL_COUNT)
                return;
            encoders_[static_cast<size_t>(msg.id_moteur - 1)].set(msg);
        });
    speed_pub_ = create_publisher<robot_interfaces::msg::MotorState>(robot::SPEED_TOPIC, 12);
    angular_pub_ = create_publisher<robot_interfaces::msg::MotorState>(robot::ANGULAR_TOPIC, 12);
    state_pub_ = create_publisher<robot_interfaces::msg::Motors>(robot::MOTOR_TOPIC,
                                                                 rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(timing::PERIOD, [this]() { update(); });
}

void MotorNode::update() {
    const auto time = std::chrono::steady_clock::now();
    if (command_.fresh(time, timing::ORDER_LIFETIME)) {
        // À l'arrêt, les roues restent braquées comme elles étaient
        const auto targets = wheelTargets(command_.value());
        targets_.speed = targets.speed;
        if (command_.value().v != 0)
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
        const auto &encoder = encoders_[i].value();
        state.ok = state.ok && encoder.ok && encoders_[i].fresh(time, timing::ORDER_LIFETIME);
        state.speed[i] = encoder.speed;
        state.encoder[i] = encoder.encoder;
        state.angle[i] = static_cast<float>(targets_.angle_deg[i]);
    }
    state_pub_->publish(state);
}

} // namespace robot::motor

/**
 * @file motor.cpp
 * @brief Nœud `motor`.
 */
#include "robot/motor/motor.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        robot::MOTOR_CMD_TOPIC, 10, [this](const geometry_msgs::msg::Twist &msg) {
            command_.set(limit({msg.linear.x, msg.angular.z}, max_speed_));
        });
    encoder_sub_ =
        create_subscription<JointState>(robot::ENCODER_TOPIC, rclcpp::SensorDataQoS(),
                                        [this](const JointState &msg) { encoder_.set(msg); });
    speed_pub_ = create_publisher<JointState>(robot::SPEED_TOPIC, 10);
    angular_pub_ = create_publisher<JointState>(robot::ANGULAR_TOPIC, 10);
    state_pub_ = create_publisher<JointState>(robot::MOTOR_TOPIC, rclcpp::SensorDataQoS());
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

    JointState speed, angular;
    speed.header.stamp = angular.header.stamp = now();
    for (size_t i = 0; i < WHEELS.size(); ++i) {
        speed.name.push_back(WHEELS[i].name);
        speed.velocity.push_back(targets_.speed[i] / WHEEL_RADIUS_M);
        if (WHEELS[i].steerable) {
            angular.name.push_back(WHEELS[i].name);
            angular.position.push_back(targets_.angle_deg[i] * M_PI / 180.0);
        }
    }
    speed_pub_->publish(speed);
    angular_pub_->publish(angular);

    if (!encoder_.fresh(time, timing::ORDER_LIFETIME))
        return; // le Mega ne répond pas : pas d'état
    // Les tableaux d'un JointState ont tous la même taille : NaN = pas de mesure
    constexpr double UNKNOWN = std::numeric_limits<double>::quiet_NaN();
    JointState state = encoder_.value();
    encoder_ = {}; // chaque mesure est publiée une seule fois : Mega muet, `motor` se tait aussi
    state.position.resize(state.name.size(), UNKNOWN);
    state.velocity.resize(state.name.size(), UNKNOWN);
    for (size_t i = 0; i < angular.name.size(); ++i) {
        state.name.push_back(angular.name[i] + "_steer");
        state.position.push_back(angular.position[i]);
        state.velocity.push_back(UNKNOWN);
    }
    state_pub_->publish(state);
}

} // namespace robot::motor

/**
 * @file rover.cpp
 * @brief Nœud `main` : choix de l'ordre envoyé aux moteurs.
 */
#include "robot/rover.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <algorithm>
#include <cmath>

#include <robot_common/params.hpp>

namespace robot {

namespace {

// Places relevées dans le modèle 3D
constexpr Point UL_FRONT_LEFT{0.164, 0.045};   ///< UL1.
constexpr Point UL_FRONT_RIGHT{0.164, -0.045}; ///< UL2.
constexpr Point UL_REAR{-0.164, 0.0};          ///< UL3.

/**
 * @brief Rassemble ce que voient le lidar et les ultrasons.
 *
 * Le lidar est en haut du rover : il ne voit pas les obstacles bas, les ultrasons oui.
 *
 * @param in résumé des capteurs.
 * @return les points, depuis le centre du rover.
 */
std::vector<Point> obstacles(const robot_interfaces::msg::Sensors &in) {
    std::vector<Point> points;
    if (in.lidar_ok) {
        for (size_t i = 0; i < in.lidar.ranges_m.size(); ++i) {
            const double range = in.lidar.ranges_m[i];
            if (range <= 0)
                continue; // pas de mesure
            const double angle =
                static_cast<double>(i) * in.lidar.angle_increment_deg * M_PI / 180.0;
            points.push_back(
                {in.lidar.x + range * std::cos(angle), in.lidar.y + range * std::sin(angle)});
        }
    }
    if (in.ul_ok[0])
        addSonar(points, UL_FRONT_LEFT, false, in.ul_mm[0] / 1000.0);
    if (in.ul_ok[1])
        addSonar(points, UL_FRONT_RIGHT, false, in.ul_mm[1] / 1000.0);
    if (in.ul_ok[2])
        addSonar(points, UL_REAR, true, in.ul_mm[2] / 1000.0);
    return points;
}

} // namespace

RoverNode::RoverNode(const rclcpp::NodeOptions &options) : Node("main", options) {
    stop_if_lifted_ = robot_common::setting(*this, "stop_if_lifted", true,
                                            "ignorer les ordres quand le rover est porté");
    lift_ = LiftDetector(robot_common::number(*this, "tipped_deg", 45, 10, 180,
                                              "inclinaison du rover renversé, degrés"));
    stop_at_obstacle_ = robot_common::setting(*this, "stop_at_obstacle", true,
                                              "ralentir puis s'arrêter devant un obstacle");
    guard_ = ObstacleGuard(robot_common::number(*this, "stop_distance", 0.25, 0.1, 2,
                                                "espace gardé entre les roues et l'obstacle, m"));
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

motor::Drive RoverNode::avoid(const motor::Drive &drive, bool sensors_ok) {
    blocked_ = false;
    free_m_ = -1;
    if (!stop_at_obstacle_ || drive.v == 0)
        return drive;
    const auto &in = sensors_.value();
    const char *side = drive.v > 0 ? "devant" : "derrière";
    const bool sonar_ok = drive.v > 0 ? in.ul_ok[0] || in.ul_ok[1] : in.ul_ok[2];
    if (!sensors_ok || !(in.lidar_ok || sonar_ok)) {
        blocked_ = true;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Ni lidar ni ultrason %s : ordre ignoré. Pour rouler sans capteur, "
                             "régler stop_at_obstacle à false",
                             side);
        return {};
    }
    const auto allowed = guard_.apply(obstacles(in), drive);
    blocked_ = guard_.blocked();
    if (std::isfinite(guard_.free()))
        free_m_ = guard_.free();
    if (blocked_)
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Obstacle %s à %.2f m : arrêt", side,
                             guard_.free());
    return allowed;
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
    const auto drive = avoid(motor::limit({order.v, order.omega}, std::abs(order.v)), sensors_ok);
    order.v = static_cast<float>(drive.v);
    order.omega = static_cast<float>(drive.omega);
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
    state.blocked = blocked_;
    state.free_m = static_cast<float>(free_m_);
    state.v = order.v;
    state.omega = order.omega;
    state_pub_->publish(state);
}

} // namespace robot

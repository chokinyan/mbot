/**
 * @file rover.cpp
 * @brief Nœud `main` : choix de l'ordre envoyé aux moteurs.
 */
#include "robot/rover.hpp"
#include "robot/diagnostics.hpp"
#include "robot/imu_math.hpp"
#include "robot/timing.hpp"

#include <cmath>

#include <robot_common/params.hpp>

namespace robot {

namespace {

// Places relevées dans le modèle 3D
constexpr Point UL_FRONT_LEFT{0.164, 0.045};   ///< UL1.
constexpr Point UL_FRONT_RIGHT{0.164, -0.045}; ///< UL2.
constexpr Point UL_REAR{-0.164, 0.0};          ///< UL3.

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
    moving_gyro_ =
        robot_common::number(*this, "moving_gyro", 0.12, 0, 35, "seuil de mouvement, rad/s");
    moving_accel_ =
        robot_common::number(*this, "moving_accel", 0.6, 0, 80, "seuil de mouvement, m/s²");
    robot_common::warnUnknown(*this);

    const auto qos = rclcpp::SensorDataQoS();
    subs_ = {
        create_subscription<geometry_msgs::msg::Twist>(
            DEBUG_CMD_TOPIC, 10,
            [this](const geometry_msgs::msg::Twist &msg) { command_.set(msg); }),
        create_subscription<sensor_msgs::msg::Imu>(
            IMU_TOPIC, qos, [this](const sensor_msgs::msg::Imu &msg) { onImu(msg); }),
        create_subscription<sensor_msgs::msg::LaserScan>(
            LIDAR_TOPIC, qos, [this](const sensor_msgs::msg::LaserScan &msg) { scan_.set(msg); }),
        create_subscription<sensor_msgs::msg::Range>(UL_TOPIC, qos,
                                                     [this](const sensor_msgs::msg::Range &msg) {
                                                         const size_t i =
                                                             ulIndex(msg.header.frame_id);
                                                         if (i < ul_m_.size())
                                                             ul_m_[i].set(msg.range);
                                                     }),
        create_subscription<sensor_msgs::msg::JointState>(
            MOTOR_TOPIC, qos,
            [this](const sensor_msgs::msg::JointState &msg) { motors_.set(msg); }),
        create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf_static", rclcpp::QoS(10).transient_local(),
            [this](const tf2_msgs::msg::TFMessage &msg) {
                for (const auto &tf : msg.transforms)
                    if (tf.child_frame_id == LASER_FRAME)
                        lidar_place_ = {tf.transform.translation.x, tf.transform.translation.y};
            }),
    };
    motor_pub_ = create_publisher<geometry_msgs::msg::Twist>(MOTOR_CMD_TOPIC, 10);
    state_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(MAIN_TOPIC, qos);
    timer_ = create_wall_timer(timing::PERIOD, [this]() { update(); });
}

void RoverNode::onImu(const sensor_msgs::msg::Imu &msg) {
    imu_.set(msg);
    const auto &gyro = msg.angular_velocity;
    const auto &accel = msg.linear_acceleration;
    const auto up = gravity(msg.orientation);
    const bool turning = msg.angular_velocity_covariance[0] >= 0 && // -1 : pas de mesure
                         std::hypot(gyro.x, gyro.y, gyro.z) > moving_gyro_;
    const bool pushed =
        msg.linear_acceleration_covariance[0] >= 0 &&
        std::hypot(accel.x - up[0], accel.y - up[1], accel.z - up[2]) > moving_accel_;
    if (turning || pushed)
        last_motion_ = Clock::now();
}

bool RoverNode::lidarOk() const {
    return lidar_place_ && scan_.fresh(Clock::now(), timing::SENSOR_LIFETIME);
}

bool RoverNode::ulOk(size_t i) const {
    return ul_m_[i].fresh(Clock::now(), timing::SENSOR_LIFETIME);
}

// Le lidar est en haut du rover : il ne voit pas les obstacles bas, les ultrasons oui.
std::vector<Point> RoverNode::obstacles() const {
    std::vector<Point> points;
    if (lidarOk()) {
        const auto &scan = scan_.value();
        for (size_t i = 0; i < scan.ranges.size(); ++i) {
            const double range = scan.ranges[i];
            if (!(range >= scan.range_min && range <= scan.range_max))
                continue; // infini ou NaN : pas de mesure
            const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
            points.push_back({lidar_place_->x + range * std::cos(angle),
                              lidar_place_->y + range * std::sin(angle)});
        }
    }
    const Point places[ULTRASON_NUMBERS] = {UL_FRONT_LEFT, UL_FRONT_RIGHT, UL_REAR};
    for (size_t i = 0; i < ul_m_.size(); ++i)
        if (ulOk(i) && std::isfinite(ul_m_[i].value()))
            addSonar(points, places[i], i == 2, ul_m_[i].value());
    return points;
}

motor::Drive RoverNode::avoid(const motor::Drive &drive) {
    blocked_ = false;
    free_m_ = -1;
    if (!stop_at_obstacle_ || drive.v == 0)
        return drive;
    const char *side = drive.v > 0 ? "devant" : "derrière";
    const bool sonar_ok = drive.v > 0 ? ulOk(0) || ulOk(1) : ulOk(2);
    if (!lidarOk() && !sonar_ok) {
        blocked_ = true;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Ni lidar ni ultrason %s : ordre ignoré. Pour rouler sans capteur, "
                             "régler stop_at_obstacle à false",
                             side);
        return {};
    }
    const auto allowed = guard_.apply(obstacles(), drive);
    blocked_ = guard_.blocked();
    if (std::isfinite(guard_.free()))
        free_m_ = guard_.free();
    if (blocked_)
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Obstacle %s à %.2f m : arrêt", side,
                             guard_.free());
    return allowed;
}

void RoverNode::update() {
    const auto time = Clock::now();
    const bool imu_ok = imu_.fresh(time, timing::SENSOR_LIFETIME); // muette : ni porté ni renversé
    // maintenu 0,3 s : un mouvement à la main passe sans cesse par des vitesses nulles
    const bool moving =
        imu_ok && last_motion_ && time - *last_motion_ < std::chrono::milliseconds(300);
    const double tilt = imu_ok ? tiltDegrees(imu_.value().orientation) : 0.0;
    lift_.update(time, moving, tilt, was_stopped_);

    motor::Drive order; // zéro : arrêt
    if (command_.fresh(time, timing::ORDER_LIFETIME))
        order = {command_.value().linear.x, command_.value().angular.z};
    if (stop_if_lifted_ && lift_.lifted()) {
        if (order.v != 0 || order.omega != 0)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Rover %s (penché de %.0f degrés) : ordre ignoré "
                                 "(réglage stop_if_lifted)",
                                 lift_.tipped() ? "renversé" : "porté", tilt);
        order = {};
    }
    order = avoid(motor::limit(order, std::abs(order.v)));
    was_stopped_ = order.v == 0 && order.omega == 0;
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = order.v;
    cmd.angular.z = order.omega;
    motor_pub_->publish(cmd);

    using diagnostic_msgs::msg::DiagnosticStatus;
    diagnostic_msgs::msg::DiagnosticArray state;
    state.header.stamp = now();
    state.status.push_back(device("imu", imu_ok));
    state.status.push_back(device("lidar", lidarOk()));
    state.status.push_back(device("ul", ulOk(0) && ulOk(1) && ulOk(2)));
    state.status.push_back(device("mega", motors_.fresh(time, timing::WHEELS_LIFETIME)));
    const char *summary = lift_.tipped()   ? "renversé"
                          : lift_.lifted() ? "porté"
                          : blocked_       ? "bloqué"
                                           : "ok";
    const bool fine = !lift_.lifted() && !blocked_;
    state.status.push_back(status("rover", fine ? DiagnosticStatus::OK : DiagnosticStatus::WARN,
                                  summary,
                                  {{"lifted", lift_.lifted()},
                                   {"tipped", lift_.tipped()},
                                   {"blocked", blocked_},
                                   {"free_m", free_m_},
                                   {"v", order.v},
                                   {"omega", order.omega}}));
    state_pub_->publish(state);
}

} // namespace robot

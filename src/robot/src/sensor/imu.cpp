/**
 * @file imu.cpp
 * @brief Nœud `imu` : thread du capteur, publications et services.
 */
#include "robot/sensor/imu.hpp"
#include "robot/node.hpp"

#include <algorithm>
#include <cmath>

using namespace std::chrono_literals;

namespace robot::sensor {

ImuNode::ImuNode(const rclcpp::NodeOptions &options) : Node("imu", options) {
    declare_parameter("i2c_device", "/dev/i2c-1");
    declare_parameter("i2c_address", 0x4A);   // ou 0x4B
    declare_parameter("magnetometer", true); // false : cap relatif, insensible aux moteurs
    const auto names = declare_parameter(
        "detectors", std::vector<std::string>{"stability", "stability_change", "tap", "shake", "flip",
                                              "pickup", "tilt", "significant_motion"});
    moving_gyro_ = declare_parameter("moving_gyro", 0.12);  // rad/s
    moving_accel_ = declare_parameter("moving_accel", 0.6); // m/s²

    std::vector<driver::ImuFeature> features;
    const auto add = [&](const std::string &name) {
        driver::ImuFeature feature;
        if (driver::imuFeature(name, feature))
            features.push_back(feature);
        else if (!name.empty())
            RCLCPP_ERROR(get_logger(), "Détecteur inconnu dans « detectors » : %s", name.c_str());
    };
    add("gyro"); // toujours actifs : « moving » en dépend
    add("acceleration");
    for (const auto &name : names)
        if (name != "gyro" && name != "acceleration")
            add(name);
    sensor_.setFeatures(features);

    pub_ = create_publisher<robot_interfaces::msg::Imu>(robot::IMU_TOPIC, rclcpp::SensorDataQoS());
    motion_pub_ = create_publisher<robot_interfaces::msg::ImuMotion>(robot::IMU_MOTION_TOPIC,
                                                                     rclcpp::SensorDataQoS());
    event_pub_ = create_publisher<robot_interfaces::msg::ImuEvent>(robot::IMU_EVENT_TOPIC, 20);
    save_service_ =
        addService("~/save_calibration", [this]() { return sensor_.saveCalibration(); });
    zero_service_ = addService("~/zero_yaw", [this]() { return sensor_.zeroYaw(); });
    thread_ = std::thread([this]() { run(); });
}

ImuNode::~ImuNode() {
    stop_ = true;
    if (thread_.joinable())
        thread_.join();
}

rclcpp::Service<ImuNode::Trigger>::SharedPtr ImuNode::addService(const std::string &name,
                                                                 std::function<bool()> action) {
    // Réponse différée : le capteur peut mettre 1 s, l'exécuteur ne doit pas l'attendre
    return create_service<Trigger>(
        name, [this, action](std::shared_ptr<rclcpp::Service<Trigger>> service,
                             std::shared_ptr<rmw_request_id_t> id, Trigger::Request::SharedPtr) {
            const std::lock_guard<std::mutex> lock(requests_mutex_);
            requests_.push_back([action, service, id](bool ready) {
                Trigger::Response response;
                response.success = ready && action();
                response.message = response.success ? "fait"
                                   : ready          ? "refusé ou sans réponse du capteur"
                                                    : "IMU absente";
                service->send_response(*id, response);
            });
        });
}

void ImuNode::serve(bool ready) {
    // Vider la liste d'abord : exécuter une demande est long, le verrou ne doit pas durer
    std::deque<std::function<void(bool)>> requests;
    {
        const std::lock_guard<std::mutex> lock(requests_mutex_);
        requests.swap(requests_);
    }
    for (const auto &request : requests)
        request(ready);
}

void ImuNode::run() {
    const auto device = get_parameter("i2c_device").as_string();
    const int address = static_cast<int>(get_parameter("i2c_address").as_int());
    const uint8_t report = get_parameter("magnetometer").as_bool()
                               ? driver::Bno08x::ROTATION_VECTOR
                               : driver::Bno08x::GAME_ROTATION_VECTOR;

    while (!stop_ && rclcpp::ok()) {
        if (!sensor_.begin(device, address, report)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "IMU absente : %s",
                                 sensor_.error().c_str());
            // 2 s avant de réessayer, sans laisser les services sans réponse
            for (int i = 0; i < 20 && !stop_ && rclcpp::ok(); ++i) {
                serve(false);
                std::this_thread::sleep_for(100ms);
            }
            continue;
        }
        RCLCPP_INFO(get_logger(), "IMU prête (%s, 0x%02X)", device.c_str(),
                    static_cast<unsigned>(address));

        const auto start = std::chrono::steady_clock::now();
        bool checked = false;
        while (!stop_ && rclcpp::ok()) {
            if (!sensor_.poll() || sensor_.secondsSinceMeasure() > 2.0) {
                RCLCPP_ERROR(get_logger(), "IMU perdue, reconnexion");
                break;
            }
            driver::Orientation o;
            if (sensor_.take(o))
                publish(o);
            driver::ImuEvent e;
            while (sensor_.take(e))
                publish(e);
            serve(true);
            // 2 s : le temps que la puce ait répondu pour toutes les fonctions
            if (!checked && std::chrono::steady_clock::now() - start > 2s) {
                reportUnconfirmed();
                checked = true;
            }
            std::this_thread::sleep_for(5ms);
        }
    }
    sensor_.end();
}

void ImuNode::publish(const driver::Orientation &o) {
    robot_interfaces::msg::Imu msg;
    msg.header.stamp = now() + rclcpp::Duration(std::chrono::microseconds(o.offset_us));
    msg.header.frame_id = "imu_link";
    msg.roll = o.roll_deg; // degrés
    msg.pitch = o.pitch_deg;
    msg.yaw = o.yaw_deg;
    msg.calibration = o.accuracy;
    pub_->publish(msg);

    const driver::ImuMotion &m = sensor_.motion();
    const auto norm = [](const double (&v)[3]) { return std::hypot(v[0], v[1], v[2]); };
    const auto time = std::chrono::steady_clock::now();
    if (norm(m.gyro) > moving_gyro_ || norm(m.accel) > moving_accel_)
        last_motion_ = time;

    robot_interfaces::msg::ImuMotion motion;
    motion.header = msg.header;
    std::copy(std::begin(m.gyro), std::end(m.gyro), motion.gyro.begin());
    std::copy(std::begin(m.accel), std::end(m.accel), motion.accel.begin());
    motion.tilt_deg = static_cast<float>(
        std::acos(std::clamp(1 - 2 * (o.qx * o.qx + o.qy * o.qy), -1.0, 1.0)) * 180.0 / M_PI);
    // maintenu 0,3 s : un mouvement à la main passe sans cesse par des vitesses nulles
    motion.moving = last_motion_ != decltype(last_motion_){} && time - last_motion_ < 300ms;
    motion.stability = m.stability;
    motion.steps = m.steps;
    motion.activity = m.activity;
    motion_pub_->publish(motion);
}

void ImuNode::publish(const driver::ImuEvent &e) {
    robot_interfaces::msg::ImuEvent msg;
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";
    msg.type = e.id;
    msg.value = e.value;
    msg.text = driver::describe(e);
    event_pub_->publish(msg);
}

// Toutes les puces BNO08x n'ont pas les mêmes fonctions : dire lesquelles manquent.
void ImuNode::reportUnconfirmed() {
    std::string missing;
    for (const auto &feature : sensor_.features())
        if (!sensor_.confirmed(feature.id))
            missing += std::string(" ") + driver::imuFeatureName(feature.id);
    if (missing.empty())
        RCLCPP_INFO(get_logger(), "Toutes les fonctions demandées à l'IMU sont actives");
    else
        RCLCPP_WARN(get_logger(), "Fonctions non confirmées par l'IMU :%s", missing.c_str());
}

} // namespace robot::sensor

/**
 * @file imu.cpp
 * @brief Nœud `imu` : thread du capteur, publications et services.
 */
#include "robot/sensor/imu.hpp"
#include "robot/imu_math.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <robot_common/params.hpp>

using namespace std::chrono_literals;

namespace robot::sensor {

ImuNode::ImuNode(const rclcpp::NodeOptions &options, std::unique_ptr<driver::Bno08x> sensor,
                 const std::string &name)
    : Node(name, options), sensor_(std::move(sensor)) {
    using namespace robot_common;
    const bool second = name == robot::IMU2_TOPIC;
    const bool enabled = setting(*this, "enabled", !second, "cette IMU est montée");
    device_ = setting<std::string>(*this, "i2c_device", "/dev/i2c-1", "bus I2C");
    address_ = integer(*this, "i2c_address", second ? 0x4B : 0x4A, 0x08, 0x77,
                       "adresse I2C : 0x4A ou 0x4B");
    report_ = setting(*this, "magnetometer", false, "cap par rapport au nord")
                  ? driver::Bno08x::ROTATION_VECTOR
                  : driver::Bno08x::GAME_ROTATION_VECTOR;
    const auto names =
        setting<std::vector<std::string>>(*this, "detectors",
                                          {"stability_change", "tap", "shake", "flip", "pickup",
                                           "tilt", "significant_motion"},
                                          "détecteurs de la puce à activer");
    warnUnknown(*this);
    if (!enabled)
        return; // ni topic, ni service, ni thread

    std::vector<driver::ImuFeature> features;
    const auto add = [&](const std::string &detector) {
        driver::ImuFeature feature;
        if (driver::imuFeature(detector, feature))
            features.push_back(feature);
        else if (!detector.empty())
            RCLCPP_ERROR(get_logger(), "Détecteur inconnu dans « detectors » : %s",
                         detector.c_str());
    };
    add("gyro"); // toujours actifs : ils remplissent le message `imu`
    add("acceleration");
    for (const auto &detector : names)
        if (detector != "gyro" && detector != "acceleration")
            add(detector);
    sensor_->setFeatures(features);

    pub_ = create_publisher<sensor_msgs::msg::Imu>(name, rclcpp::SensorDataQoS());
    // transient_local : qui arrive plus tard reçoit la dernière valeur
    accuracy_pub_ = create_publisher<std_msgs::msg::UInt8>(name + robot::IMU_ACCURACY_SUFFIX,
                                                           rclcpp::QoS(1).transient_local());
    event_pub_ = create_publisher<std_msgs::msg::String>(name + robot::IMU_EVENT_SUFFIX, 20);
    save_service_ =
        addService("~/save_calibration", [this]() { return sensor_->saveCalibration(); });
    zero_service_ = addService("~/zero_yaw", [this]() { return sensor_->zeroYaw(); });
    worker_.start({[this] { return open(); }, [this] { return step(); }, [this] { sensor_->end(); },
                   [this] { serve(false); }, // les services répondent même sans IMU
                   [this](const std::string &what) {
                       RCLCPP_ERROR(get_logger(), "IMU, erreur inattendue : %s", what.c_str());
                   }});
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

bool ImuNode::open() {
    if (!sensor_->begin(device_, address_, report_)) {
        // Pas RCLCPP_WARN_THROTTLE : son délai serait partagé, une IMU ferait taire l'autre
        const auto time = std::chrono::steady_clock::now();
        if (!warned_ || time - *warned_ >= 10s) {
            RCLCPP_WARN(get_logger(), "IMU absente (%s, 0x%02X) : %s", device_.c_str(),
                        static_cast<unsigned>(address_), sensor_->error().c_str());
            warned_ = time;
        }
        return false;
    }
    RCLCPP_INFO(get_logger(), "IMU prête (%s, 0x%02X)", device_.c_str(),
                static_cast<unsigned>(address_));
    opened_ = std::chrono::steady_clock::now();
    warned_.reset(); // si elle disparaît, le dire tout de suite
    checked_ = false;
    return true;
}

bool ImuNode::step() {
    const std::chrono::duration<double> silence = timing::DEVICE_SILENCE;
    if (!sensor_->poll() || sensor_->secondsSinceMeasure() > silence.count()) {
        RCLCPP_ERROR(get_logger(), "IMU perdue, reconnexion");
        return false;
    }
    driver::Orientation o;
    if (sensor_->take(o))
        publish(o);
    driver::ImuEvent e;
    while (sensor_->take(e))
        publish(e);
    serve(true);
    // 2 s : le temps que la puce ait répondu pour toutes les fonctions
    if (!checked_ && std::chrono::steady_clock::now() - opened_ > 2s) {
        reportUnconfirmed();
        checked_ = true;
    }
    worker_.sleep(5ms);
    return true;
}

void ImuNode::publish(const driver::Orientation &o) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = now() + rclcpp::Duration(std::chrono::microseconds(o.offset_us));
    msg.header.frame_id = std::string(get_name()) + robot::IMU_FRAME_SUFFIX;
    msg.orientation.x = o.qx;
    msg.orientation.y = o.qy;
    msg.orientation.z = o.qz;
    msg.orientation.w = o.qw;

    const driver::ImuMotion &m = sensor_->motion();
    msg.angular_velocity.x = m.gyro[0];
    msg.angular_velocity.y = m.gyro[1];
    msg.angular_velocity.z = m.gyro[2];
    // La puce a retiré la gravité, le message standard la contient : la remettre
    const auto up = robot::gravity(msg.orientation);
    msg.linear_acceleration.x = m.accel[0] + up[0];
    msg.linear_acceleration.y = m.accel[1] + up[1];
    msg.linear_acceleration.z = m.accel[2] + up[2];
    // Covariance : 0 = inconnue, -1 = mesure absente
    if (!sensor_->confirmed(driver::Bno08x::GYROSCOPE))
        msg.angular_velocity_covariance[0] = -1;
    if (!sensor_->confirmed(driver::Bno08x::LINEAR_ACCELERATION))
        msg.linear_acceleration_covariance[0] = -1;
    pub_->publish(msg);

    if (o.accuracy != accuracy_) {
        accuracy_ = o.accuracy;
        std_msgs::msg::UInt8 accuracy;
        accuracy.data = o.accuracy;
        accuracy_pub_->publish(accuracy);
    }
}

void ImuNode::publish(const driver::ImuEvent &e) {
    std_msgs::msg::String msg;
    msg.data = driver::describe(e);
    event_pub_->publish(msg);
}

// Toutes les puces BNO08x n'ont pas les mêmes fonctions : dire lesquelles manquent.
void ImuNode::reportUnconfirmed() {
    std::string missing;
    for (const auto &feature : sensor_->features())
        if (!sensor_->confirmed(feature.id))
            missing += std::string(" ") + driver::imuFeatureName(feature.id);
    if (missing.empty())
        RCLCPP_INFO(get_logger(), "Toutes les fonctions demandées à l'IMU sont actives");
    else
        RCLCPP_WARN(get_logger(), "Fonctions non confirmées par l'IMU :%s", missing.c_str());
}

} // namespace robot::sensor

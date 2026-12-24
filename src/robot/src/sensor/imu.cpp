#include "robot/sensor/imu.hpp"
#include "robot/node.hpp"

using namespace std::chrono_literals;

namespace robot::sensor {

ImuNode::ImuNode(const rclcpp::NodeOptions &options) : Node("imu", options) {
    declare_parameter("i2c_device", "/dev/i2c-1");
    declare_parameter("i2c_address", 0x4A);   // ou 0x4B
    declare_parameter("magnetometer", true); // false : cap relatif, insensible aux moteurs
    pub_ = create_publisher<robot_interfaces::msg::Imu>(robot::IMU_TOPIC, rclcpp::SensorDataQoS());
    thread_ = std::thread([this]() { run(); });
}

ImuNode::~ImuNode() {
    stop_ = true;
    if (thread_.joinable())
        thread_.join();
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
            for (int i = 0; i < 20 && !stop_ && rclcpp::ok(); ++i)
                std::this_thread::sleep_for(100ms);
            continue;
        }
        RCLCPP_INFO(get_logger(), "IMU prête (%s, 0x%02X)", device.c_str(),
                    static_cast<unsigned>(address));

        while (!stop_ && rclcpp::ok()) {
            if (!sensor_.poll() || sensor_.secondsSinceMeasure() > 2.0) {
                RCLCPP_ERROR(get_logger(), "IMU perdue, reconnexion");
                break;
            }
            driver::Orientation o;
            if (sensor_.take(o))
                publish(o);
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
}

} // namespace robot::sensor

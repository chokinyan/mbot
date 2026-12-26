/**
 * @file ultrason.cpp
 * @brief Nœud `ul`.
 */
#include "robot/sensor/ultrason.hpp"

#include <stdexcept>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

namespace robot::sensor {

UltrasonNode::UltrasonNode(const rclcpp::NodeOptions &options) : Node("ul", options) {
    // Numéros GPIO (BCM) de UL1, UL2, UL3
    declare_parameter("gpio_chip", "/dev/gpiochip0");
    declare_parameter("trig_gpio", std::vector<int64_t>{17, 10, 5});
    declare_parameter("echo_gpio", std::vector<int64_t>{27, 9, 6});
    if (get_parameter("trig_gpio").as_integer_array().size() != sensors_.size() ||
        get_parameter("echo_gpio").as_integer_array().size() != sensors_.size())
        throw std::invalid_argument("ul : il faut 3 valeurs dans trig_gpio et echo_gpio");
    pub_ = create_publisher<robot_interfaces::msg::UltraSon>(robot::UL_TOPIC,
                                                             rclcpp::SensorDataQoS());
    thread_ = std::thread([this]() { run(); });
}

UltrasonNode::~UltrasonNode() {
    stop_ = true;
    if (thread_.joinable())
        thread_.join();
}

void UltrasonNode::run() {
    const auto chip = get_parameter("gpio_chip").as_string();
    const auto trig = get_parameter("trig_gpio").as_integer_array();
    const auto echo = get_parameter("echo_gpio").as_integer_array();
    std::array<Clock::time_point, ULTRASON_NUMBERS> retry{}, last_warning{};

    while (!stop_ && rclcpp::ok()) {
        for (size_t i = 0; i < sensors_.size() && !stop_; ++i) {
            const auto start = Clock::now();
            auto &sensor = sensors_[i];
            bool ok = sensor.isOpen();
            if (!ok && start >= retry[i]) {
                retry[i] = start + 2s;
                ok = sensor.begin(chip, static_cast<unsigned>(trig[i]),
                                  static_cast<unsigned>(echo[i]));
            }
            robot_interfaces::msg::UltraSon msg;
            if (ok && sensor.measure(msg.distance)) {
                msg.header.stamp = now();
                msg.header.frame_id = "ul" + std::to_string(i + 1) + "_link";
                msg.id = static_cast<uint8_t>(i + 1);
                pub_->publish(msg);
            } else if (last_warning[i] == Clock::time_point{} || start - last_warning[i] > 10s) {
                last_warning[i] = start;
                RCLCPP_WARN(get_logger(), "UL%zu absent : %s", i + 1, sensor.error().c_str());
            }
            // 60 ms entre deux tirs, sinon un capteur entend l'écho du précédent
            std::this_thread::sleep_until(start + 60ms);
        }
    }
}

} // namespace robot::sensor

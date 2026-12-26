/**
 * @file ultrason.cpp
 * @brief Nœud `ul`.
 */
#include "robot/sensor/ultrason.hpp"

#include <cmath>
#include <limits>

#include <robot_common/params.hpp>

using namespace std::chrono_literals;

namespace robot::sensor {

UltrasonNode::UltrasonNode(const rclcpp::NodeOptions &options) : Node("ul", options) {
    chip_ =
        robot_common::setting<std::string>(*this, "gpio_chip", "/dev/gpiochip0", "contrôleur GPIO");
    const auto trig = gpios("trig_gpio", {17, 10, 5});
    const auto echo = gpios("echo_gpio", {27, 9, 6});
    robot_common::warnUnknown(*this);
    for (size_t i = 0; i < sonars_.size(); ++i) {
        sonars_[i].trig = trig[i];
        sonars_[i].echo = echo[i];
    }
    pub_ = create_publisher<sensor_msgs::msg::Range>(robot::UL_TOPIC, rclcpp::SensorDataQoS());

    driver::Device device;
    device.open = [] { return true; }; // chaque capteur s'ouvre à part : l'un peut manquer
    device.step = [this] {
        for (size_t i = 0; i < sonars_.size() && !worker_.stopping(); ++i)
            measure(sonars_[i], i + 1);
        return true;
    };
    device.crashed = [this](const std::string &what) {
        RCLCPP_ERROR(get_logger(), "Ultrasons, erreur inattendue : %s", what.c_str());
    };
    worker_.start(std::move(device));
}

std::array<unsigned, ULTRASON_NUMBERS> UltrasonNode::gpios(const std::string &name,
                                                           const std::vector<int64_t> &fallback) {
    const auto values = robot_common::setting(*this, name, fallback, "GPIO (BCM) de UL1, UL2, UL3");
    std::array<unsigned, ULTRASON_NUMBERS> out{};
    if (values.size() != out.size())
        throw robot_common::ConfigError("ul : il faut 3 valeurs dans « " + name + " »");
    for (size_t i = 0; i < out.size(); ++i) {
        if (values[i] < 0 || values[i] > 57)
            throw robot_common::ConfigError("ul : « " + name + " » contient un GPIO inexistant");
        out[i] = static_cast<unsigned>(values[i]);
    }
    return out;
}

void UltrasonNode::measure(Sonar &sonar, size_t id) {
    const auto start = Clock::now();
    bool ok = sonar.sensor.isOpen();
    if (!ok && start >= sonar.retry) {
        sonar.retry = start + 2s;
        ok = sonar.sensor.begin(chip_, sonar.trig, sonar.echo);
    }
    uint32_t distance_mm = 0;
    if (ok && sonar.sensor.measure(distance_mm)) {
        sensor_msgs::msg::Range msg;
        msg.header.stamp = now();
        msg.header.frame_id = robot::UL_FRAMES[id - 1];
        msg.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
        msg.field_of_view = static_cast<float>(M_PI / 6); // cône de 30 degrés, en tout
        msg.min_range = 0.02f;
        msg.max_range = 4.0f;
        msg.range = distance_mm > 0 ? static_cast<float>(distance_mm) / 1000.0f
                                    : std::numeric_limits<float>::infinity();
        pub_->publish(msg);
    } else if (sonar.last_warning == Clock::time_point{} || start - sonar.last_warning > 10s) {
        sonar.last_warning = start;
        RCLCPP_WARN(get_logger(), "UL%zu absent : %s", id, sonar.sensor.error().c_str());
    }
    // 60 ms entre deux tirs, sinon un capteur entend l'écho du précédent
    const auto rest = start + 60ms - Clock::now();
    if (rest > 0ms)
        worker_.sleep(std::chrono::ceil<std::chrono::milliseconds>(rest));
}

} // namespace robot::sensor

#include "robot/motor/angular.hpp"
#include "robot/motor/encoder.hpp"
#include "robot/motor/speed.hpp"
#include "robot/node.hpp"
#include "robot/sensor/imu.hpp"
#include "robot/sensor/lidar.hpp"
#include "robot/sensor/ultrason.hpp"

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/imu.hpp>
#include <robot_interfaces/msg/lidar.hpp>
#include <robot_interfaces/msg/motor_state.hpp>
#include <std_msgs/msg/string.hpp>

using namespace rclcpp;
using namespace std_msgs;
using namespace std::chrono_literals;

// Texte recopié par le relais, selon le type du message
std::string to_text(const msg::String &in) { return in.data; }

std::string to_text(const robot_interfaces::msg::MotorState &in) {
    return "speed=" + std::to_string(in.speed) + " angle=" + std::to_string(in.angle) +
           " ok=" + (in.ok ? "true" : "false");
}

std::string to_text(const robot_interfaces::msg::Imu &in) {
    return "roll=" + std::to_string(in.roll) + " pitch=" + std::to_string(in.pitch) +
           " yaw=" + std::to_string(in.yaw) + " calibration=" + std::to_string(in.calibration);
}

std::string to_text(const robot_interfaces::msg::Lidar &in) {
    int valid = 0;
    float nearest = 0;
    for (const float range : in.ranges_m) {
        if (range <= 0)
            continue;
        ++valid;
        if (nearest == 0 || range < nearest)
            nearest = range;
    }
    return "freq=" + std::to_string(in.scan_frequency_hz) + " mesures=" + std::to_string(valid) +
           "/" + std::to_string(in.ranges_m.size()) + " plus_proche=" + std::to_string(nearest);
}

template <typename MsgT>
SubscriptionBase::SharedPtr relay_one(const Node::SharedPtr &node,
                                      const Publisher<msg::String>::SharedPtr &pub,
                                      const std::string &input) {
    return node->create_subscription<MsgT>(input, SensorDataQoS(), [pub, input](const MsgT &in) {
        msg::String out;
        out.data = input + ": " + to_text(in);
        pub->publish(out);
    });
}

// Recopie les messages de plusieurs topics sur un seul, précédés de leur provenance
void relay(const Node::SharedPtr &node, const std::string &output,
           const std::vector<std::string> &inputs, std::vector<SubscriptionBase::SharedPtr> &subs) {
    auto pub = node->create_publisher<msg::String>(output, 100);
    for (const auto &input : inputs) {
        if (input == robot::SPEED_TOPIC) {
            subs.push_back(relay_one<robot_interfaces::msg::MotorState>(node, pub, input));
        } else if (input == robot::IMU_TOPIC) {
            subs.push_back(relay_one<robot_interfaces::msg::Imu>(node, pub, input));
        } else if (input == robot::LIDAR_TOPIC) {
            subs.push_back(relay_one<robot_interfaces::msg::Lidar>(node, pub, input));
        } else {
            subs.push_back(relay_one<msg::String>(node, pub, input));
        }
    }
}

int main(int argc, char **argv) {
    init(argc, argv);

    auto node = Node::make_shared("main");

    std::vector<SubscriptionBase::SharedPtr> subs;
    std::vector<std::string> motors(robot::MOTOR_TOPICS.begin(), robot::MOTOR_TOPICS.end());
    motors.push_back(robot::MOTOR_CMD_TOPIC);
    const std::vector<std::string> sensors(robot::SENSOR_TOPICS.begin(),
                                           robot::SENSOR_TOPICS.end());

    std::vector<std::string> all = motors;
    all.insert(all.end(), sensors.begin(), sensors.end());
    all.push_back("hello");

    relay(node, "motor", motors, subs);
    relay(node, "sensor", sensors, subs);
    relay(node, "main", all, subs);

    const std::vector<Node::SharedPtr> nodes = {
        node,
        std::make_shared<robot::sensor::ImuNode>(),
        std::make_shared<robot::sensor::LidarNode>(),
        std::make_shared<robot::sensor::UltrasonNode>(),
        std::make_shared<robot::motor::EncoderNode>(),
        std::make_shared<robot::motor::SpeedNode>(),
        std::make_shared<robot::motor::AngularNode>(),
    };

    executors::SingleThreadedExecutor executor;
    for (const auto &n : nodes) {
        executor.add_node(n);
    }
    executor.spin();

    shutdown(nullptr, "End of communication !");
    return 0;
}

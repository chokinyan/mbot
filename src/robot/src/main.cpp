#include "robot/motor/angular.hpp"
#include "robot/motor/encoder.hpp"
#include "robot/motor/speed.hpp"
#include "robot/node.hpp"
#include "robot/sensor/imu.hpp"
#include "robot/sensor/lidar.hpp"
#include "robot/sensor/ultrason.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace rclcpp;
using namespace std_msgs;
using namespace std::chrono_literals;

// Recopie les messages de plusieurs topics sur un seul, précédés de leur provenance
void relay(const Node::SharedPtr &node, const std::string &output,
           const std::vector<std::string> &inputs,
           std::vector<Subscription<msg::String>::SharedPtr> &subs) {
    auto pub = node->create_publisher<msg::String>(output, 100);
    for (const auto &input : inputs) {
        subs.push_back(node->create_subscription<msg::String>(input, SensorDataQoS(),
                                                              [pub, input](const msg::String &in) {
                                                                  msg::String out;
                                                                  out.data = input + ": " + in.data;
                                                                  pub->publish(out);
                                                              }));
    }
}

int main(int argc, char **argv) {
    init(argc, argv);

    auto node = Node::make_shared("main");

    std::vector<Subscription<msg::String>::SharedPtr> subs;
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

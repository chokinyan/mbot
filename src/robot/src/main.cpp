#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace rclcpp;
using namespace std_msgs;

int main(int argc, char **argv) {
    init(argc, argv);
    auto node = Node::make_shared("robot");
    auto pub = node->create_publisher<msg::String>("hello", 10);

    msg::String msg;
    msg.data = "hello world";

    rclcpp::Rate rate(10); // 10 Hz
    while (rclcpp::ok()) {
        pub->publish(msg);
        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}

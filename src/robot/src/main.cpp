#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace rclcpp;
using namespace std_msgs;

void test(const msg::String::SharedPtr message) {
    RCLCPP_INFO(get_logger("robot"), "Received: '%s'", message->data.c_str());
}

int main(int argc, char **argv) {
    init(argc, argv);
    auto node = Node::make_shared("robot");
    auto pub = node->create_publisher<msg::String>("hello", 10);
    auto sub = node->create_subscription<msg::String>("hello", 10, test);
    msg::String msg;
    msg.data = "hello world";

    Rate rate(100); // 10 Hz
    while (ok()) {
        pub->publish(msg);
        spin_some(node);
        rate.sleep();
    }

    shutdown(nullptr, "End of communication !");
    return 0;
}

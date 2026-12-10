#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace rclcpp;
using namespace std_msgs;

int main(int argc, char **argv) {
    init(argc, argv);
    auto node = Node::make_shared("main");
    auto pub = node->create_publisher<msg::String>("hello", 10);
    msg::String msg;
    msg.data = "hello world";

    Rate rate(100);
    while (ok()) {
        pub->publish(msg);
        rate.sleep();
    }

    shutdown(nullptr, "End of communication !");
    return 0;
}

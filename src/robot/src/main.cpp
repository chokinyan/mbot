#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("spammer");
  auto pub = node->create_publisher<std_msgs::msg::String>("hello", 10);

  std_msgs::msg::String msg;
  msg.data = "hello world";

  rclcpp::Rate rate(10);  // 10 Hz
  while (rclcpp::ok()) {
    pub->publish(msg);
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}

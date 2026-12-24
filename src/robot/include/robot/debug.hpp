#pragma once

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace robot {

// Recopie tous les topics en texte sur « debug », précédés de leur provenance.
// Sert seulement à observer : aucune logique ne doit en dépendre.
class DebugNode : public rclcpp::Node {
  public:
    explicit DebugNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    template <typename MsgT> void relay(const std::string &topic);

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
};

} // namespace robot

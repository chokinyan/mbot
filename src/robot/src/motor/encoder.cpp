/**
 * @file encoder.cpp
 * @brief Nœud `encoder`.
 */
#include "robot/motor/encoder.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

namespace robot::motor {

EncoderNode::EncoderNode(std::shared_ptr<driver::MegaLink> link, const rclcpp::NodeOptions &options)
    : Node("encoder", options), link_(std::move(link)) {
    pub_ = create_publisher<robot_interfaces::msg::Encoder>(robot::ENCODER_TOPIC,
                                                            rclcpp::SensorDataQoS().keep_last(12));
    timer_ = create_wall_timer(timing::PERIOD, [this]() { publish(); });
}

void EncoderNode::publish() {
    MegaState state;
    const bool ok = link_->state(state);
    if (!ok) {
        const auto error = link_->error();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Mega absent : %s",
                             error.empty() ? "port ouvert mais rien reçu" : error.c_str());
    } else if (state.flags & MEGA_STATE_SAFETY) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Mega en arrêt de sécurité : il ne reçoit pas nos trames");
    }
    robot_interfaces::msg::Encoder msg;
    msg.header.stamp = now();
    msg.ok = ok;
    for (size_t i = 0; i < driver::MegaLink::WHEELS; ++i) {
        msg.id_moteur = static_cast<int8_t>(i + 1);
        msg.encoder = state.ticks[i];
        msg.speed = ok ? static_cast<float>(state.speed_mm_s[i]) / 1000.0f : 0.0f;
        pub_->publish(msg);
    }
}

} // namespace robot::motor

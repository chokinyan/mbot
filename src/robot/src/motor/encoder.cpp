/**
 * @file encoder.cpp
 * @brief Nœud `encoder`.
 */
#include "robot/motor/encoder.hpp"
#include "robot/motor/kinematics.hpp"
#include "robot/node.hpp"
#include "robot/timing.hpp"

#include <cmath>

#include <robot_common/params.hpp>

namespace robot::motor {

EncoderNode::EncoderNode(std::shared_ptr<driver::MegaLink> link, const rclcpp::NodeOptions &options)
    : Node("encoder", options), link_(std::move(link)) {
    ticks_per_turn_ = robot_common::number(*this, "ticks_per_turn", 0, 0, 1e6,
                                           "impulsions par tour de roue, 0 = inconnu");
    robot_common::warnUnknown(*this);
    pub_ = create_publisher<sensor_msgs::msg::JointState>(robot::ENCODER_TOPIC,
                                                          rclcpp::SensorDataQoS());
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
    if (!ok)
        return; // silence = pas de mesure
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    for (const Wheel &wheel : WHEELS) {
        const auto i = static_cast<size_t>(wheel.id - 1);
        msg.name.push_back(wheel.name);
        msg.velocity.push_back(state.speed_mm_s[i] / 1000.0 / WHEEL_RADIUS_M);
        if (ticks_per_turn_ > 0)
            msg.position.push_back(state.ticks[i] / ticks_per_turn_ * 2 * M_PI);
    }
    pub_->publish(msg);
}

} // namespace robot::motor

/**
 * @file speed.hpp
 * @brief Nœud `speed` : vitesse des roues.
 */
#pragma once

#include "robot/driver/mega_link.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/motor_state.hpp>

namespace robot::motor {

/**
 * @brief Transmet au Mega la vitesse des 6 roues.
 *
 * Reçoit un MotorState par roue sur `speed` et n'utilise que son champ `speed`. Un message dont
 * `ok` est faux est ignoré : la consigne de la roue expire et MegaLink arrête tout.
 */
class SpeedNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud et l'abonne à son topic.
     * @param link liaison avec le Mega, partagée (voir MotorNode::link()).
     * @param options options ROS du nœud ; la valeur par défaut convient.
     */
    explicit SpeedNode(std::shared_ptr<driver::MegaLink> link,
                       const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    std::shared_ptr<driver::MegaLink> link_; ///< Liaison partagée avec le Mega.
    rclcpp::Subscription<robot_interfaces::msg::MotorState>::SharedPtr sub_; ///< Entrée `speed`.
};

} // namespace robot::motor

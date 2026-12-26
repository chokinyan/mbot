/**
 * @file angular.hpp
 * @brief Nœud `angular` : angle des roues directrices.
 */
#pragma once

#include "robot/driver/mega_link.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/motor_state.hpp>

namespace robot::motor {

/**
 * @brief Transmet au Mega l'angle des 4 roues directrices.
 *
 * Reçoit un MotorState par roue sur `angular` et n'utilise que son champ `angle`. Un message dont
 * `ok` est faux est ignoré.
 */
class AngularNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud et l'abonne à son topic.
     * @param link liaison avec le Mega, partagée (voir MotorNode::link()).
     * @param options options ROS du nœud ; la valeur par défaut convient.
     */
    explicit AngularNode(std::shared_ptr<driver::MegaLink> link,
                         const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    std::shared_ptr<driver::MegaLink> link_; ///< Liaison partagée avec le Mega.
    rclcpp::Subscription<robot_interfaces::msg::MotorState>::SharedPtr sub_; ///< Entrée `angular`.
};

} // namespace robot::motor

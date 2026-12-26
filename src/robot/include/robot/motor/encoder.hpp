/**
 * @file encoder.hpp
 * @brief Nœud `encoder` : mesures des roues.
 */
#pragma once

#include "robot/driver/mega_link.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/encoder.hpp>

namespace robot::motor {

/**
 * @brief Publie les encodeurs reçus du Mega, un message par roue, 20 fois par seconde.
 *
 * Si le Mega ne répond plus, publie quand même, avec `ok` à faux et une vitesse nulle.
 */
class EncoderNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud et lance sa minuterie de 50 ms.
     * @param link liaison avec le Mega, partagée (voir MotorNode::link()).
     * @param options options ROS du nœud ; la valeur par défaut convient.
     */
    explicit EncoderNode(std::shared_ptr<driver::MegaLink> link,
                         const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    /// @brief Publie les 6 roues. Appelée toutes les 50 ms.
    void publish();

    std::shared_ptr<driver::MegaLink> link_; ///< Liaison partagée avec le Mega.
    rclcpp::Publisher<robot_interfaces::msg::Encoder>::SharedPtr pub_; ///< Sortie `encoder`.
    rclcpp::TimerBase::SharedPtr timer_;                               ///< Appelle publish().
};

} // namespace robot::motor

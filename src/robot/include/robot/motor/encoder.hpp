/**
 * @file encoder.hpp
 * @brief Nœud `encoder` : mesures des roues.
 */
#pragma once

#include "robot/driver/mega_link.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace robot::motor {

/**
 * @brief Publie les encodeurs reçus du Mega, 20 fois par seconde.
 *
 * Un JointState pour les 6 roues : `velocity` en rad/s, + = avancer. `position` (rad) n'est rempli
 * que si `ticks_per_turn` est réglé. Si le Mega ne répond plus, ne publie rien.
 *
 * Paramètre (robot.yaml, section `/encoder`) : `ticks_per_turn`.
 */
class EncoderNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud et lance sa minuterie de 50 ms.
     * @param link liaison avec le Mega, partagée (voir MotorNode::link()).
     * @param options options ROS du nœud ; la valeur par défaut convient.
     * @throws robot_common::ConfigError si `ticks_per_turn` est négatif.
     */
    explicit EncoderNode(std::shared_ptr<driver::MegaLink> link,
                         const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    /// @brief Publie les 6 roues si le Mega répond. Appelée toutes les 50 ms.
    void publish();

    double ticks_per_turn_ = 0;              ///< Paramètre du même nom, 0 = inconnu.
    std::shared_ptr<driver::MegaLink> link_; ///< Liaison partagée avec le Mega.
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_; ///< Sortie `encoder`.
    rclcpp::TimerBase::SharedPtr timer_;                               ///< Appelle publish().
};

} // namespace robot::motor

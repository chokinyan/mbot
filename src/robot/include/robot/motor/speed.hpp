/**
 * @file speed.hpp
 * @brief Nœud `speed` : vitesse des roues.
 */
#pragma once

#include "robot/driver/mega_link.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace robot::motor {

/**
 * @brief Transmet au Mega la vitesse des 6 roues.
 *
 * Reçoit un JointState sur `speed` : `name` = roue (FL, FR...), `velocity` = rotation en rad/s,
 * + = avancer. Une roue absente du message n'est pas mise à jour : sa consigne expire et MegaLink
 * arrête tout.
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
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_; ///< Entrée `speed`.
};

} // namespace robot::motor

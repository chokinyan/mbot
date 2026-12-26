/**
 * @file debug.hpp
 * @brief Nœud `debug` : tout le trafic du rover en texte.
 */
#pragma once

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace robot {

/**
 * @brief Recopie tous les topics en texte sur `debug`, précédés de leur provenance.
 *
 * Exemple de ligne : `imu: roll=0.1 pitch=-0.2 yaw=45 gyro=0 0 0 accel=0 0 9.8`.
 * Sert seulement à observer : aucune logique ne doit en dépendre.
 *
 * Pour y ajouter un topic : écrire une fonction `print()` pour son type et un appel à relay(), tous
 * deux dans debug.cpp.
 */
class DebugNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : abonnement à tous les topics.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     */
    explicit DebugNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    /**
     * @brief Recopie un topic en texte. Ne fabrique rien si personne n'écoute `debug`.
     * @tparam MsgT type du message ; il doit avoir sa fonction `print()` dans debug.cpp.
     * @param topic nom du topic à recopier.
     */
    template <typename MsgT> void relay(const std::string &topic);

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_; ///< Sortie : topic `debug`.
    std::vector<rclcpp::SubscriptionBase::SharedPtr>
        subs_; ///< Un abonnement par topic, gardé en vie ici.
};

} // namespace robot

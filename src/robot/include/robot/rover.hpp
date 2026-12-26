/**
 * @file rover.hpp
 * @brief Nœud `main` : celui qui décide.
 */
#pragma once

#include "robot/lift.hpp"

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/drive_cmd.hpp>
#include <robot_interfaces/msg/motors.hpp>
#include <robot_interfaces/msg/rover_state.hpp>
#include <robot_interfaces/msg/sensors.hpp>

namespace robot {

/**
 * @brief Nœud `main` : décide de ce que fait le rover.
 *
 * Reçoit les ordres (`debug_cmd`), le résumé des capteurs (`sensor`) et des moteurs (`motor`).
 * Vingt fois par seconde, update() envoie un ordre à `motor` et publie l'état général sur `main`.
 *
 * L'ordre envoyé est nul, donc le rover s'arrête, si :
 * - aucun ordre n'est arrivé depuis 0,5 s ;
 * - le rover est porté ou renversé (LiftDetector), sauf si `stop_if_lifted` vaut `false`.
 *
 * La conduite autonome viendra ici, dans update().
 *
 * Paramètres (robot.yaml, section `/main`) : `stop_if_lifted`, `tipped_deg`.
 */
class RoverNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : paramètres, topics, minuterie de 50 ms.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     */
    explicit RoverNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

    /// @brief Choisit l'ordre à envoyer et publie l'état. Appelée toutes les 50 ms.
    void update();

    robot_interfaces::msg::DriveCmd command_; ///< Dernier ordre reçu.
    robot_interfaces::msg::Sensors sensors_;  ///< Dernier résumé des capteurs.
    robot_interfaces::msg::Motors motors_;    ///< Dernier résumé des moteurs.
    bool stop_if_lifted_ = true; ///< Paramètre du même nom.
    bool was_stopped_ = true;    ///< Le dernier ordre envoyé était nul.
    LiftDetector lift_;          ///< Porté ou renversé ?
    Clock::time_point command_time_{}; ///< Arrivée de command_ ; valeur nulle = jamais reçu.
    Clock::time_point sensors_time_{}; ///< Arrivée de sensors_.
    Clock::time_point motors_time_{};  ///< Arrivée de motors_.

    rclcpp::Subscription<robot_interfaces::msg::DriveCmd>::SharedPtr cmd_sub_;   ///< Entrée `debug_cmd`.
    rclcpp::Subscription<robot_interfaces::msg::Sensors>::SharedPtr sensor_sub_; ///< Entrée `sensor`.
    rclcpp::Subscription<robot_interfaces::msg::Motors>::SharedPtr motor_sub_;   ///< Entrée `motor`.
    rclcpp::Publisher<robot_interfaces::msg::DriveCmd>::SharedPtr motor_pub_;    ///< Sortie `motor_cmd`.
    rclcpp::Publisher<robot_interfaces::msg::RoverState>::SharedPtr state_pub_;  ///< Sortie `main`.
    rclcpp::TimerBase::SharedPtr timer_; ///< Appelle update().
};

} // namespace robot

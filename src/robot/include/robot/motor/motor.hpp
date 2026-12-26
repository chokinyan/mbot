/**
 * @file motor.hpp
 * @brief Nœud `motor` : de l'ordre du rover aux consignes des roues.
 */
#pragma once

#include "robot/driver/mega_link.hpp"
#include "robot/motor/kinematics.hpp"

#include <array>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/drive_cmd.hpp>
#include <robot_interfaces/msg/encoder.hpp>
#include <robot_interfaces/msg/motor_state.hpp>
#include <robot_interfaces/msg/motors.hpp>

namespace robot::motor {

/**
 * @brief Traduit l'ordre du rover en consignes par roue, et résume les encodeurs.
 *
 * - Aller : `motor_cmd` -> limit() -> wheelTargets() -> `speed` et `angular`.
 * - Retour : `encoder` (une roue par message) -> `motor` (les 6 roues ensemble).
 *
 * Les consignes sont répétées toutes les 50 ms, car MegaLink les oublie après 300 ms. Sans ordre
 * depuis 0,5 s, les vitesses passent à zéro.
 *
 * Paramètres (robot.yaml, section `/motor`) : `port`, `baudrate`, `servo_ids`, `max_speed`.
 */
class MotorNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud et ouvre la liaison avec le Mega.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     * @throws std::invalid_argument si `servo_ids` n'a pas 4 valeurs prises parmi 1, 3, 4 et 6.
     */
    explicit MotorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    /// @brief Liaison avec le Mega, à donner à SpeedNode, AngularNode et EncoderNode.
    /// @return le pointeur partagé, jamais nul.
    std::shared_ptr<driver::MegaLink> link() const { return link_; }

  private:
    using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

    /// @brief Publie les consignes et le résumé des roues. Appelée toutes les 50 ms.
    void update();

    std::shared_ptr<driver::MegaLink> link_; ///< Seul accès au port série du Mega.
    double max_speed_ = 0;                   ///< Paramètre `max_speed`, en m/s.
    Drive command_;                          ///< Dernier ordre, déjà limité.
    Clock::time_point command_time_{};       ///< Arrivée de command_ ; valeur nulle = jamais reçu.
    WheelTargets targets_;                   ///< Consignes en cours.
    std::array<robot_interfaces::msg::Encoder, WHEEL_COUNT> encoders_; ///< Dernière mesure de chaque roue.
    std::array<Clock::time_point, WHEEL_COUNT> encoder_time_{}; ///< Arrivée de chaque mesure.

    rclcpp::Subscription<robot_interfaces::msg::DriveCmd>::SharedPtr cmd_sub_;    ///< Entrée `motor_cmd`.
    rclcpp::Subscription<robot_interfaces::msg::Encoder>::SharedPtr encoder_sub_; ///< Entrée `encoder`.
    rclcpp::Publisher<robot_interfaces::msg::MotorState>::SharedPtr speed_pub_;   ///< Sortie `speed`.
    rclcpp::Publisher<robot_interfaces::msg::MotorState>::SharedPtr angular_pub_; ///< Sortie `angular`.
    rclcpp::Publisher<robot_interfaces::msg::Motors>::SharedPtr state_pub_; ///< Sortie `motor`.
    rclcpp::TimerBase::SharedPtr timer_; ///< Appelle update().
};

} // namespace robot::motor

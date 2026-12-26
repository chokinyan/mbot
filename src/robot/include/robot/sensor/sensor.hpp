/**
 * @file sensor.hpp
 * @brief Nœud `sensor` : résumé de tous les capteurs.
 */
#pragma once

#include "robot/node.hpp"

#include <array>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/imu.hpp>
#include <robot_interfaces/msg/imu_motion.hpp>
#include <robot_interfaces/msg/lidar.hpp>
#include <robot_interfaces/msg/sensors.hpp>
#include <robot_interfaces/msg/ultra_son.hpp>

namespace robot::sensor {

/**
 * @brief Rassemble imu, lidar et ul en un seul message Sensors pour `main`, 20 fois par seconde.
 *
 * Chaque capteur a un champ `..._ok`, faux s'il n'a rien envoyé depuis 1 s. Ses valeurs sont alors
 * les dernières connues : il faut les ignorer.
 */
class SensorNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : abonnements et minuterie de 50 ms.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     */
    explicit SensorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

    /// @brief Publie le résumé. Appelée toutes les 50 ms.
    void publish();

    robot_interfaces::msg::Sensors state_; ///< Résumé, rempli au fil des messages reçus.
    Clock::time_point imu_time_{};   ///< Arrivée du dernier `imu` ; valeur nulle = jamais reçu.
    Clock::time_point lidar_time_{}; ///< Arrivée du dernier `lidar`.
    std::array<Clock::time_point, ULTRASON_NUMBERS> ul_time_{}; ///< Arrivée du dernier `ul`, par capteur.

    rclcpp::Subscription<robot_interfaces::msg::Imu>::SharedPtr imu_sub_;          ///< Entrée `imu`.
    rclcpp::Subscription<robot_interfaces::msg::ImuMotion>::SharedPtr motion_sub_; ///< Entrée `imu_motion`.
    rclcpp::Subscription<robot_interfaces::msg::Lidar>::SharedPtr lidar_sub_;      ///< Entrée `lidar`.
    rclcpp::Subscription<robot_interfaces::msg::UltraSon>::SharedPtr ul_sub_;      ///< Entrée `ul`.
    rclcpp::Publisher<robot_interfaces::msg::Sensors>::SharedPtr pub_; ///< Sortie `sensor`.
    rclcpp::TimerBase::SharedPtr timer_; ///< Appelle publish().
};

} // namespace robot::sensor

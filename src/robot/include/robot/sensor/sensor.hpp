/**
 * @file sensor.hpp
 * @brief Nœud `sensor` : résumé de tous les capteurs.
 */
#pragma once

#include "robot/latest.hpp"
#include "robot/node.hpp"

#include <array>
#include <limits>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>

namespace robot::sensor {

/**
 * @brief Rassemble imu, lidar et ul en un seul état lisible, 20 fois par seconde.
 *
 * Publie un `diagnostic_msgs/DiagnosticArray` sur `sensor` : un élément par capteur, avec le niveau
 * STALE s'il n'a rien envoyé depuis 1 s. Sert à observer ; `main` lit directement les capteurs.
 */
class SensorNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : abonnements et minuterie de 50 ms.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     */
    explicit SensorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    /// @brief Publie le résumé. Appelée toutes les 50 ms.
    void publish();

    /// @brief Obstacle le plus proche d'un tour de lidar.
    struct Obstacle {
        float distance_m = std::numeric_limits<float>::infinity(); ///< Infini = aucun.
        float direction_deg = 0; ///< 0 = devant, sens antihoraire.
    };

    /// @brief Décrit une IMU. @param name son nom. @param imu sa dernière mesure. @return son état.
    static diagnostic_msgs::msg::DiagnosticStatus
    describe(const std::string &name, const Latest<sensor_msgs::msg::Imu> &imu);

    Latest<sensor_msgs::msg::Imu> imu_;  ///< Dernier `imu`.
    Latest<sensor_msgs::msg::Imu> imu2_; ///< Dernier `imu2`.
    Latest<Obstacle> obstacle_;         ///< Tiré du dernier `lidar`.
    std::array<Latest<float>, ULTRASON_NUMBERS> ul_m_; ///< Dernière distance de chaque ultrason.

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;         ///< Entrée `imu`.
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu2_sub_;        ///< Entrée `imu2`.
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_; ///< Entrée `lidar`.
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr ul_sub_;        ///< Entrée `ul`.
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_; ///< Sortie `sensor`.
    rclcpp::TimerBase::SharedPtr timer_; ///< Appelle publish().
};

} // namespace robot::sensor

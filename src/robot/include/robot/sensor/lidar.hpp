/**
 * @file lidar.hpp
 * @brief Nœud `lidar` : distances tout autour du rover.
 */
#pragma once

#include "robot/driver/worker.hpp"
#include "robot/driver/ydlidar_x4.hpp"

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace robot::sensor {

/**
 * @brief Publie les tours du lidar YDLIDAR X4 sur `lidar`.
 *
 * Chaque tour est rangé en 360 cases d'un degré : la case 0 est devant, puis on tourne vers la
 * gauche (`sensor_msgs/LaserScan`, `+inf` = pas de mesure).
 * La lecture se fait dans un thread, qui se reconnecte seul si le lidar est débranché.
 *
 * La place du lidar sur le rover est publiée une fois sur `/tf_static`, comme le veut ROS.
 *
 * Paramètres (robot.yaml, section `/lidar`) : `port`, `baudrate`, `angle_offset_deg`, `x`, `y`,
 * `z`.
 *
 * @see robot::driver::YdlidarX4
 */
class LidarNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : paramètres, topic, puis lancement du thread.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     * @throws robot_common::ConfigError si un réglage est inutilisable.
     */
    explicit LidarNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    /// @brief Ouvre le lidar et lance son moteur. @return faux s'il est absent.
    bool open();
    /// @brief Lit et publie. @return faux si le lidar est perdu.
    bool step();
    /**
     * @brief Range un tour dans ses 360 cases et le publie.
     * @param scan tour complet donné par le driver.
     */
    void publish(const driver::LidarScan &scan);

    std::string port_;            ///< Paramètre `port` ; `auto` = chercher.
    unsigned baudrate_ = 0;       ///< Paramètre `baudrate`.
    driver::YdlidarX4 sensor_;    ///< Le lidar. Réservé au thread.
    double angle_offset_deg_ = 0; ///< Ajouté à chaque angle, si le lidar est monté de travers.
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;  ///< Sortie `lidar`.
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_; ///< Sortie `/tf_static`.
    driver::Worker worker_; ///< Le flux série doit être vidé en continu. Son arrêt coupe le moteur.
};

} // namespace robot::sensor

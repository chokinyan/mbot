/**
 * @file rover.hpp
 * @brief Nœud `main` : celui qui décide.
 */
#pragma once

#include "robot/latest.hpp"
#include "robot/lift.hpp"
#include "robot/node.hpp"
#include "robot/obstacle.hpp"

#include <array>
#include <chrono>
#include <optional>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace robot {

/**
 * @brief Nœud `main` : décide de ce que fait le rover.
 *
 * Reçoit les ordres (`debug_cmd`), les capteurs (`imu`, `lidar`, `ul`) et les roues (`motor`).
 * Vingt fois par seconde, update() envoie un ordre sur `motor_cmd` (`geometry_msgs/Twist`) et
 * publie l'état général sur `main` (`diagnostic_msgs/DiagnosticArray`).
 *
 * L'ordre envoyé est nul, donc le rover s'arrête, si :
 * - aucun ordre n'est arrivé depuis 0,5 s ;
 * - le rover est porté ou renversé (LiftDetector), sauf si `stop_if_lifted` vaut `false` ;
 * - un obstacle est trop proche sur sa trajectoire (ObstacleGuard), ou plus aucun capteur ne voit
 * de ce côté, sauf si `stop_at_obstacle` vaut `false`. Il ralentit avant.
 *
 * La conduite autonome viendra ici, dans update().
 *
 * Paramètres (robot.yaml, section `/main`) : `stop_if_lifted`, `tipped_deg`,
 * `moving_gyro`, `moving_accel`, `stop_at_obstacle`, `stop_distance`.
 */
class RoverNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : paramètres, topics, minuterie de 50 ms.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     * @throws robot_common::ConfigError si un réglage est inutilisable.
     */
    explicit RoverNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    /// @brief Choisit l'ordre à envoyer et publie l'état. Appelée toutes les 50 ms.
    void update();
    /// @brief Repère un mouvement du rover. @param msg mesure de l'IMU.
    void onImu(const sensor_msgs::msg::Imu &msg);
    /**
     * @brief Limite l'ordre selon les obstacles.
     * @param drive ordre réalisable.
     * @return l'ordre permis.
     */
    motor::Drive avoid(const motor::Drive &drive);
    /// @brief Rassemble ce que voient les capteurs qui répondent.
    /// @return les points, depuis le centre du rover.
    std::vector<Point> obstacles() const;
    /// @brief Le lidar répond et sa place est connue. @return vrai si ses mesures sont utilisables.
    bool lidarOk() const;
    /// @brief Un ultrason répond-il ? @param i 0 à 2, voir #UL_FRAMES. @return vrai si oui.
    bool ulOk(size_t i) const;

    using Clock = std::chrono::steady_clock;       ///< Horloge qui n'est jamais remise à l'heure.
    Latest<geometry_msgs::msg::Twist> command_;    ///< Dernier ordre.
    Latest<sensor_msgs::msg::Imu> imu_;            ///< Dernier `imu`.
    Latest<sensor_msgs::msg::LaserScan> scan_;     ///< Dernier `lidar`.
    std::array<Latest<float>, ULTRASON_NUMBERS> ul_m_; ///< Dernières distances, en m.
    Latest<sensor_msgs::msg::JointState> motors_;  ///< Dernier `motor`.
    std::optional<Point> lidar_place_;             ///< Place du lidar, reçue par `/tf_static`.
    std::optional<Clock::time_point> last_motion_; ///< Dernier dépassement d'un seuil.
    double moving_gyro_ = 0;                       ///< Paramètre du même nom, en rad/s.
    double moving_accel_ = 0;                      ///< Paramètre du même nom, en m/s².
    bool stop_if_lifted_ = true;                   ///< Paramètre du même nom.
    bool was_stopped_ = true;                      ///< Le dernier ordre envoyé était nul.
    bool stop_at_obstacle_ = true;                 ///< Paramètre du même nom.
    bool blocked_ = false;                         ///< Arrêté par avoid().
    double free_m_ = -1;                           ///< Distance libre, -1 = rien de proche.
    ObstacleGuard guard_;                          ///< Vitesse permise près d'un obstacle.
    LiftDetector lift_;                            ///< Porté ou renversé ?

    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;           ///< Toutes les entrées.
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr motor_pub_; ///< Sortie `motor_cmd`.
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
        state_pub_;                      ///< Sortie `main`.
    rclcpp::TimerBase::SharedPtr timer_; ///< Appelle update().
};

} // namespace robot

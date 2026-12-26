/**
 * @file imu.hpp
 * @brief Nœud `imu` : orientation, mouvement et détections.
 */
#pragma once

#include "robot/driver/bno08x.hpp"
#include "robot/driver/worker.hpp"
#include "robot/node.hpp"

#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/trigger.hpp>

/// @brief Les nœuds des capteurs. Chaque capteur a son thread, pour ne jamais bloquer les autres.
namespace robot::sensor {

/**
 * @brief Publie ce que mesure une IMU BNO08x.
 *
 * Un nœud par IMU : `imu`, et `imu2` si le rover en a une deuxième. Le nom du nœud est aussi le
 * début de ses topics, de son repère et de sa section dans robot.yaml. Ci-dessous, pour `imu` :
 *
 * Tout l'I2C se passe dans un thread à part (driver::Worker), qui se reconnecte seul si l'IMU
 * disparaît.
 *
 * Topics :
 * - `imu` (`sensor_msgs/Imu`, 50 Hz) : orientation, rotation en rad/s, accélération en m/s² ;
 * - `imu_accuracy` (`std_msgs/UInt8`) : précision de 0 à 3, quand elle change ;
 * - `imu_event` (`std_msgs/String`) : chaque détection, en clair.
 *
 * Comme le veut `sensor_msgs/Imu`, l'accélération contient la gravité : 9,81 vers le haut à
 * l'arrêt. Une covariance à -1 veut dire que l'IMU ne donne pas cette mesure.
 *
 * Services : `/imu/save_calibration`, `/imu/zero_yaw`.
 *
 * Un service arrive dans l'exécuteur, mais seul le thread a le droit de parler au capteur. La
 * demande est donc rangée dans requests_, et le thread l'exécute puis répond :
 * @code
 * exécuteur : addService() --> requests_ --> thread : serve() --> réponse
 * @endcode
 *
 * Paramètres (robot.yaml, section `/imu`) : `enabled`, `i2c_device`, `i2c_address`,
 * `magnetometer`, `detectors`.
 *
 * @see robot::driver::Bno08x
 */
class ImuNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : paramètres, topics, services, puis lancement du thread.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     * @param sensor driver à utiliser ; les tests donnent ici un capteur simulé.
     * @param name nom du nœud : #IMU_TOPIC ou #IMU2_TOPIC.
     * @throws robot_common::ConfigError si un réglage est inutilisable.
     */
    explicit ImuNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions(),
                     std::unique_ptr<driver::Bno08x> sensor = std::make_unique<driver::Bno08x>(),
                     const std::string &name = robot::IMU_TOPIC);

  private:
    /// @brief Ouvre le capteur. @return faux s'il est absent.
    bool open();
    /// @brief Lit et publie ce que le capteur a envoyé. @return faux s'il est perdu.
    bool step();
    /**
     * @brief Publie une mesure (`imu`) et, si elle a changé, la précision (`imu_accuracy`).
     * @param o mesure à publier.
     */
    void publish(const driver::Orientation &o);
    /**
     * @brief Publie une détection (`imu_event`).
     * @param e événement donné par la puce.
     */
    void publish(const driver::ImuEvent &e);
    /// @brief Écrit dans le journal les fonctions que la puce n'a pas confirmées.
    void reportUnconfirmed();

    using Trigger = std_srvs::srv::Trigger; ///< Service sans argument, qui répond succès + texte.
    /**
     * @brief Crée un service exécuté par le thread du capteur.
     * @param name nom du service ; `~/` est remplacé par `/imu/`.
     * @param action ce qu'il faut faire ; retourne vrai en cas de succès.
     * @return le service, à garder en vie.
     */
    rclcpp::Service<Trigger>::SharedPtr addService(const std::string &name,
                                                   std::function<bool()> action);
    /**
     * @brief Exécute les demandes en attente. Appelée par le thread seulement.
     * @param ready l'IMU répond ; si faux, les demandes sont refusées tout de suite.
     */
    void serve(bool ready);
    std::mutex requests_mutex_; ///< Protège requests_, utilisé par deux threads.
    std::deque<std::function<void(bool ready)>> requests_; ///< Demandes de service en attente.

    std::string device_; ///< Paramètre `i2c_device`.
    int address_ = 0;    ///< Paramètre `i2c_address`.
    uint8_t report_ = 0; ///< Rapport d'orientation, selon `magnetometer`.
    std::chrono::steady_clock::time_point opened_{}; ///< Dernière ouverture réussie.
    std::optional<std::chrono::steady_clock::time_point> warned_; ///< Dernier « IMU absente ».
    bool checked_ = false; ///< reportUnconfirmed() déjà appelée depuis l'ouverture.
    std::unique_ptr<driver::Bno08x>
        sensor_;              ///< Le capteur. Réservé au thread après la construction.
    int accuracy_ = -1;       ///< Dernière précision publiée, -1 = aucune.
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;            ///< Les mesures.
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr accuracy_pub_;    ///< `imu_accuracy`.
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;      ///< `imu_event`.
    rclcpp::Service<Trigger>::SharedPtr save_service_; ///< `/imu/save_calibration`.
    rclcpp::Service<Trigger>::SharedPtr zero_service_; ///< `/imu/zero_yaw`.
    driver::Worker worker_; ///< L'I2C peut attendre : jamais dans l'exécuteur partagé.
};

} // namespace robot::sensor

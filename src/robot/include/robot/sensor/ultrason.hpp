/**
 * @file ultrason.hpp
 * @brief Nœud `ul` : les trois ultrasons.
 */
#pragma once

#include "robot/driver/hcsr04.hpp"
#include "robot/driver/worker.hpp"
#include "robot/node.hpp"

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>

namespace robot::sensor {

/**
 * @brief Mesure les trois ultrasons et publie sur `ul`, un message par capteur.
 *
 * Les capteurs tirent l'un après l'autre, espacés de 60 ms : ensemble, chacun entendrait l'écho des
 * autres. Chaque capteur est donc mesuré environ 5 fois par seconde. Un capteur qui ne répond pas
 * ne publie rien.
 *
 * Message `sensor_msgs/Range` : `frame_id` = `ul1_link`, `ul2_link` ou `ul3_link`, `range` en
 * mètres, `+inf` si le capteur répond mais ne voit rien.
 *
 * Paramètres (robot.yaml, section `/ul`) : `gpio_chip`, `trig_gpio`, `echo_gpio`.
 *
 * @see robot::driver::HcSr04
 */
class UltrasonNode : public rclcpp::Node {
  public:
    /**
     * @brief Construit le nœud : paramètres, topic, puis lancement du thread.
     * @param options options ROS du nœud ; la valeur par défaut convient.
     * @throws robot_common::ConfigError si `trig_gpio` ou `echo_gpio` n'a pas 3 valeurs.
     */
    explicit UltrasonNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  private:
    using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

    /// @brief Un ultrason : son driver, ses GPIO et ses derniers essais.
    struct Sonar {
        driver::HcSr04 sensor;            ///< Le capteur.
        unsigned trig = 0;                ///< GPIO de Trig.
        unsigned echo = 0;                ///< GPIO d'Echo.
        Clock::time_point retry{};        ///< Pas d'ouverture avant cet instant.
        Clock::time_point last_warning{}; ///< Dernier message « absent » ; valeur nulle = aucun.
    };

    /**
     * @brief Lit les 3 numéros GPIO d'un paramètre.
     * @param name nom du paramètre.
     * @param fallback valeurs par défaut.
     * @return les numéros de UL1, UL2 et UL3.
     */
    std::array<unsigned, ULTRASON_NUMBERS> gpios(const std::string &name,
                                                 const std::vector<int64_t> &fallback);
    /**
     * @brief Mesure un ultrason et publie.
     * @param sonar le capteur.
     * @param id 1 à 3.
     */
    void measure(Sonar &sonar, size_t id);

    std::string chip_;                           ///< Paramètre `gpio_chip`.
    std::array<Sonar, ULTRASON_NUMBERS> sonars_; ///< UL1, UL2, UL3. Réservés au thread.
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_; ///< Sortie `ul`.
    driver::Worker worker_; ///< Attendre l'écho bloque : jamais dans l'exécuteur partagé.
};

} // namespace robot::sensor

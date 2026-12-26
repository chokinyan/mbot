/**
 * @file ultrason.hpp
 * @brief Nœud `ul` : les trois ultrasons.
 */
#pragma once

#include "robot/driver/hcsr04.hpp"
#include "robot/node.hpp"

#include <array>
#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/ultra_son.hpp>

namespace robot::sensor {

/**
 * @brief Mesure les trois ultrasons et publie sur `ul`, un message par capteur.
 *
 * Les capteurs tirent l'un après l'autre, espacés de 60 ms : ensemble, chacun entendrait l'écho des
 * autres. Chaque capteur est donc mesuré environ 5 fois par seconde. Un capteur qui ne répond pas
 * ne publie rien.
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
     * @throws std::invalid_argument si `trig_gpio` ou `echo_gpio` n'a pas 3 valeurs.
     */
    explicit UltrasonNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    /// @brief Arrête le thread et attend sa fin.
    ~UltrasonNode() override;

  private:
    /// @brief Boucle du thread : les capteurs l'un après l'autre.
    void run();

    std::array<driver::HcSr04, ULTRASON_NUMBERS> sensors_; ///< UL1, UL2, UL3. Réservés au thread.
    rclcpp::Publisher<robot_interfaces::msg::UltraSon>::SharedPtr pub_; ///< Sortie `ul`.
    std::atomic<bool> stop_{false}; ///< Demande au thread de s'arrêter.
    std::thread thread_;             ///< Attendre l'écho bloque : jamais dans l'exécuteur partagé
};

} // namespace robot::sensor

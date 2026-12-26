/**
 * @file hcsr04.hpp
 * @brief Driver de l'ultrason HC-SR04, sans ROS.
 */
#pragma once

#include <cstdint>
#include <string>

namespace robot::driver {

/**
 * @brief Un ultrason HC-SR04 sur deux GPIO du Pi, par l'interface `/dev/gpiochip` du noyau.
 *
 * Une impulsion de 10 µs sur Trig lance un cri. Echo reste alors à l'état haut pendant l'aller-retour
 * du son : sa durée donne la distance.
 *
 * @warning Echo sort en 5 V : il faut un pont diviseur avant le GPIO (3,3 V maximum).
 */
class HcSr04 {
  public:
    /// Ne touche pas au matériel : c'est begin() qui réserve les GPIO.
    HcSr04() = default;
    /// Libère les GPIO.
    ~HcSr04();
    /// Copie interdite : un seul objet possède le matériel.
    HcSr04(const HcSr04 &) = delete;
    /// Copie interdite.
    HcSr04 &operator=(const HcSr04 &) = delete;

    /**
     * @brief Réserve les deux GPIO.
     * @param chip contrôleur GPIO, par exemple `/dev/gpiochip0`.
     * @param trig numéro GPIO (BCM) de Trig, pas le numéro de broche.
     * @param echo numéro GPIO (BCM) d'Echo.
     * @return faux en cas d'échec ; la raison est dans error().
     */
    bool begin(const std::string &chip, unsigned trig, unsigned echo);
    /// @brief Libère les GPIO. Sans effet s'ils ne sont pas réservés.
    void end();
    /// @brief Les deux GPIO sont-ils réservés ? @return vrai si l'on peut mesurer.
    bool isOpen() const { return trig_fd_ >= 0 && echo_fd_ >= 0; }

    /**
     * @brief Fait une mesure. Bloque 60 ms au plus.
     * @param[out] distance_mm distance en mm ; 0 = aucun obstacle à portée.
     * @return faux si le capteur ne répond pas du tout ou si le GPIO est inutilisable.
     */
    bool measure(uint32_t &distance_mm);
    /// @brief Explication du dernier échec. @return un texte en français, vide si tout va bien.
    const std::string &error() const { return error_; }

    /**
     * @brief Convertit la durée d'Echo en distance, avec le son à 343 m/s.
     * @param echo_ns durée de l'état haut, en ns.
     * @return la distance en mm ; 0 hors de la portée du capteur (2 cm à 4 m).
     */
    static uint32_t toMillimetres(uint64_t echo_ns);

  private:
    /**
     * @brief Note l'erreur et ferme tout.
     * @param message explication, relue par error().
     * @return toujours faux, pour écrire `return fail("...")`.
     */
    bool fail(const std::string &message);
    /**
     * @brief Change l'état de Trig.
     * @param high vrai = 3,3 V.
     * @return faux si le GPIO est inutilisable.
     */
    bool setTrigger(bool high);

    int trig_fd_ = -1;  ///< Descripteur de Trig, -1 = non réservé.
    int echo_fd_ = -1;  ///< Descripteur d'Echo ; y lire donne les fronts datés.
    std::string error_; ///< Dernière erreur.
};

} // namespace robot::driver

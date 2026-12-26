/**
 * @file mega_link.hpp
 * @brief Liaison série avec l'Arduino Mega, sans ROS.
 */
#pragma once

#include "robot/driver/mega_protocol.h"
#include "robot/driver/worker.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace robot::driver {

/**
 * @brief Fabrique une trame complète, prête à envoyer.
 * @param type #MEGA_CMD ou #MEGA_STATE.
 * @param data données, copiées telles quelles.
 * @param size taille des données, en octets.
 * @return synchro, type, longueur, données et somme. Format : voir mega_protocol.h.
 */
std::vector<uint8_t> megaFrame(uint8_t type, const void *data, uint8_t size);

/// @brief Retrouve les MegaState dans le flux d'octets. Aucun accès matériel, donc testable seul.
class MegaDecoder {
  public:
    /**
     * @brief Ajoute des octets reçus et décode tout ce qui est complet.
     *
     * Un message coupé en deux n'est pas un problème : le début est gardé pour l'appel suivant.
     *
     * @param data octets reçus.
     * @param n nombre d'octets.
     */
    void feed(const uint8_t *data, size_t n);
    /**
     * @brief Donne le dernier état reçu, une seule fois.
     * @param[out] out l'état ; inchangé s'il n'y a rien de nouveau.
     * @return vrai s'il y avait un nouvel état.
     */
    bool take(MegaState &out);
    /// @brief Trames refusées car leur somme est fausse. @return leur nombre ; s'il monte, vérifier
    /// le câblage.
    uint32_t badChecksums() const { return bad_checksums_; }

  private:
    std::vector<uint8_t> buffer_; ///< Octets reçus, pas encore décodés.
    MegaState state_{};           ///< Dernier état.
    bool ready_ = false;          ///< state_ attend take().
    uint32_t bad_checksums_ = 0;  ///< Voir badChecksums().
};

/**
 * @brief Seul propriétaire du port série : speed, angular et encoder passent tous par lui.
 *
 * Un thread envoie un MegaCmd toutes les 50 ms et lit les MegaState. Il se reconnecte seul.
 * setSpeed(), setAngle() et state() peuvent être appelées depuis n'importe quel thread.
 *
 * **Sécurité.** Une consigne de vitesse vit 300 ms. Si une seule des 6 n'est plus répétée, la trame
 * demande l'arrêt et interdit les moteurs. Si le Pi se tait complètement, c'est au Mega de couper
 * après #MEGA_TIMEOUT_MS.
 */
class MegaLink {
  public:
    static constexpr int WHEELS = 6;              ///< Nombre de roues, fixé par le protocole.
    static constexpr double MAX_ANGLE_DEG = 30.0; ///< Butée des roues directrices.
    /// Vie d'une consigne de vitesse.
    static constexpr std::chrono::milliseconds COMMAND_LIFETIME{300};
    static_assert(COMMAND_LIFETIME.count() < MEGA_TIMEOUT_MS, "le Pi doit s'arrêter avant le Mega");

    /**
     * @brief Lance le thread de la liaison. N'échoue jamais : voir error().
     * @param port port série, par exemple `/dev/ttyAMA0`.
     * @param baudrate 9600, 38400, 57600 ou 115200.
     * @param servo_ids identifiant de la roue braquée par S1, S2, S3 et S4.
     */
    MegaLink(std::string port, unsigned baudrate, std::array<int, 4> servo_ids);
    /// Envoie un arrêt, puis ferme le port.
    ~MegaLink();
    /// Copie interdite : un seul objet possède le matériel.
    MegaLink(const MegaLink &) = delete;
    /// Copie interdite.
    MegaLink &operator=(const MegaLink &) = delete;

    /**
     * @brief Donne la vitesse d'une roue. À répéter : une consigne vit 300 ms.
     * @param id roue, de 1 à 6. Une valeur hors limites est ignorée.
     * @param speed_m_s vitesse au sol, en m/s, + = avancer. Une valeur invalide (NaN) est ignorée.
     */
    void setSpeed(int id, double speed_m_s);
    /**
     * @brief Donne l'angle d'une roue directrice. Reste valable jusqu'au prochain appel.
     * @param id roue, de 1 à 6. Une valeur hors limites est ignorée.
     * @param angle_deg angle de la roue, + = gauche, limité à 30 degrés.
     */
    void setAngle(int id, double angle_deg);

    /**
     * @brief Dernier état reçu du Mega.
     * @param[out] out toujours rempli, même si l'état est périmé.
     * @return faux si le Mega n'a rien envoyé depuis 500 ms.
     */
    bool state(MegaState &out) const;
    /// @brief Problème en cours. @return un texte en français, vide si le port est ouvert.
    std::string error() const;

  private:
    using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

    /// @brief Ouvre et règle le port (8N1, octets bruts). @return faux en cas d'échec.
    bool open();
    /// @brief Envoie une commande si c'est l'heure, et lit. @return faux si le port est perdu.
    bool step();
    /// @brief Envoie un arrêt si le programme se termine, puis ferme le port.
    void close();
    /**
     * @brief Attend des octets et les décode.
     * @param timeout_ms attente maximale.
     * @return faux si le port est perdu.
     */
    bool receive(int timeout_ms);
    /**
     * @brief Envoie une trame de commande.
     * @param cmd commande à envoyer.
     * @return faux si le port est perdu.
     */
    bool send(const MegaCmd &cmd);
    /**
     * @brief Prépare la commande à partir des dernières consignes.
     * @return vitesses nulles et moteurs interdits si une consigne de vitesse est périmée.
     */
    MegaCmd command() const;
    /**
     * @brief Note le problème en cours.
     * @param message texte, vide = tout va bien.
     */
    void setError(const std::string &message);

    const std::string port_;             ///< Port série.
    const unsigned baudrate_;            ///< Vitesse du port.
    const std::array<int, 4> servo_ids_; ///< Roue braquée par chaque servo.

    int fd_ = -1;                   ///< Descripteur du port, utilisé par le thread seulement.
    MegaDecoder decoder_;           ///< Décodage, utilisé par le thread seulement.
    Clock::time_point next_send_{}; ///< Heure du prochain envoi, utilisée par le thread seulement.

    mutable std::mutex mutex_;               ///< Protège tout ce qui suit, jusqu'à error_.
    std::array<double, WHEELS> speed_{};     ///< Consignes de vitesse, en m/s.
    std::array<double, WHEELS> angle_deg_{}; ///< Consignes d'angle, en degrés.
    std::array<Clock::time_point, WHEELS> speed_time_{}; ///< Arrivée de chaque consigne de vitesse.
    MegaState state_{};                                  ///< Dernier état du Mega.
    Clock::time_point state_time_{};               ///< Son arrivée ; valeur nulle = jamais reçu.
    std::string error_ = "port pas encore ouvert"; ///< Voir error().

    Worker worker_; ///< Le thread.
};

} // namespace robot::driver

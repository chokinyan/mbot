/**
 * @file ydlidar_x4.hpp
 * @brief Driver série du lidar YDLIDAR X4, sans ROS.
 * @see doc/LIDAR_YDLIDAR_X4.md
 */
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot::driver {

/// @brief Une distance dans une direction.
struct LidarPoint {
    float angle_deg;  ///< [0 ; 360[, 0 = avant du lidar, sens ANTIHORAIRE (convention ROS)
    float distance_m; ///< Toujours > 0
};

/// @brief Un tour complet.
struct LidarScan {
    std::vector<LidarPoint> points; ///< Mesures valides seulement
    float frequency_hz = 0;         ///< Vitesse de rotation
};

/// @brief Compteurs, pour juger la qualité de la liaison.
struct LidarStats {
    uint32_t packets = 0;       ///< Paquets valides.
    uint32_t bad_checksums = 0; ///< Paquets refusés, somme fausse.
    uint32_t scans = 0;         ///< Tours complets.
};

/**
 * @brief Retrouve les paquets dans le flux d'octets et assemble les tours. Aucun accès matériel.
 *
 * Un paquet : `AA 55`, type, nombre de mesures, premier angle, dernier angle, somme (10 octets),
 * puis 2 octets par mesure. Les angles intermédiaires se déduisent des deux extrêmes. Un paquet de
 * type « zéro » marque le début d'un tour.
 */
class X4Decoder {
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
     * @brief Donne le dernier tour complet, une seule fois.
     * @param[out] out le tour ; inchangé s'il n'y a rien de nouveau.
     * @return vrai s'il y avait un nouveau tour.
     */
    bool take(LidarScan &out);
    /// @brief Oublie tout ce qui est en cours, avant une reconnexion. Garde les compteurs.
    void reset();
    /// @brief Compteurs cumulés. @return les compteurs.
    const LidarStats &stats() const { return stats_; }

  private:
    /**
     * @brief Ajoute les mesures d'un paquet au tour en cours.
     * @param p début d'un paquet complet et vérifié.
     */
    void onPacket(const uint8_t *p);
    /// @brief Rend le tour en cours disponible pour take().
    void finishScan();

    std::vector<uint8_t> buffer_;                        ///< Octets reçus, pas encore décodés.
    LidarScan current_;                                  ///< Tour en cours de réception.
    LidarScan complete_;                                 ///< Dernier tour complet.
    bool started_ = false;                               ///< Un premier début de tour a été vu.
    bool ready_ = false;                                 ///< complete_ attend take().
    std::chrono::steady_clock::time_point scan_start_{}; ///< Début du tour en cours.
    LidarStats stats_;                                   ///< Compteurs.
};

/**
 * @brief Le lidar lui-même : port série, moteur, début et fin du scan.
 *
 * Le lidar envoie ses mesures en continu : appeler poll() sans arrêt, sinon elles s'accumulent.
 */
class YdlidarX4 {
  public:
    /// Ne touche pas au matériel : c'est begin() qui ouvre le port.
    YdlidarX4() = default;
    /// Arrête le lidar.
    ~YdlidarX4();
    /// Copie interdite : un seul objet possède le matériel.
    YdlidarX4(const YdlidarX4 &) = delete;
    /// Copie interdite.
    YdlidarX4 &operator=(const YdlidarX4 &) = delete;

    /**
     * @brief Ouvre le port, lance le moteur et le scan, attend le premier paquet valide.
     * @param port port série, par exemple `/dev/ttyUSB0`.
     * @param baudrate vitesse ; 128000 pour le X4.
     * @return faux après 4 s sans paquet, ou si le port est inutilisable ; raison dans error().
     */
    bool begin(const std::string &port, unsigned baudrate = 128000);
    /// @brief Arrête le scan et le moteur, puis ferme le port. Sans effet si rien n'est ouvert.
    void end();

    /**
     * @brief Attend des octets et les décode.
     * @param timeout_ms attente maximale.
     * @return faux si le lidar est débranché.
     */
    bool poll(int timeout_ms);
    /**
     * @brief Donne le dernier tour complet, une seule fois.
     * @param[out] out le tour ; inchangé s'il n'y a rien de nouveau.
     * @return vrai s'il y avait un nouveau tour.
     */
    bool take(LidarScan &out) { return decoder_.take(out); }
    /// @brief Temps écoulé depuis le dernier paquet valide. @return une durée en secondes.
    double secondsSincePacket() const;

    /// @brief Compteurs de la liaison. @return les compteurs.
    const LidarStats &stats() const { return decoder_.stats(); }
    /// @brief Explication du dernier échec. @return un texte en français, vide si tout va bien.
    const std::string &error() const { return error_; }

  private:
    /**
     * @brief Note l'erreur et ferme tout.
     * @param message explication, relue par error().
     * @return toujours faux, pour écrire `return fail("...")`.
     */
    bool fail(const std::string &message);
    /**
     * @brief Règle le port : 8N1, octets bruts, vitesse non standard.
     * @param baudrate vitesse.
     * @return faux si le port refuse.
     */
    bool configure(unsigned baudrate);
    /**
     * @brief Envoie une commande de 2 octets : `A5` puis le code.
     * @param code commande.
     * @return vrai si elle est partie.
     */
    bool command(uint8_t code);
    /**
     * @brief Allume ou éteint le moteur, par la ligne DTR du port.
     * @param on vrai = allumé.
     */
    void setMotor(bool on);

    int fd_ = -1;                                         ///< Descripteur du port, -1 = fermé.
    X4Decoder decoder_;                                   ///< Décodage du flux.
    std::chrono::steady_clock::time_point last_packet_{}; ///< Dernier paquet valide.
    std::string error_;                                   ///< Dernière erreur.
};

} // namespace robot::driver

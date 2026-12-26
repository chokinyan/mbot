/**
 * @file lift.hpp
 * @brief Déduit si le rover est porté ou renversé.
 */
#pragma once

#include <chrono>

namespace robot {

/**
 * @brief Déduit si le rover est porté ou renversé. Sans ROS, donc testable seul.
 *
 * - **renversé** : penché de plus de `tipped_deg` pendant 0,3 s ;
 * - **porté** : renversé, ou bien il bouge pendant 0,5 s alors que ses moteurs sont arrêtés depuis
 *   1,5 s. S'il ne roule pas et qu'il bouge, c'est que quelqu'un le déplace.
 *
 * « Porté » ne s'efface qu'après 2 s immobile et droit : le rover ne repart pas dans les mains.
 *
 * @warning Soulevé à plat pendant qu'il roule, il n'est pas détecté : pour l'IMU, cela ressemble à
 * un sol bosselé. Voir doc/FONCTIONS_IMU.md.
 */
class LiftDetector {
  public:
    using Time = std::chrono::steady_clock::time_point; ///< Un instant.

    /**
     * @brief Construit le détecteur, rover considéré posé.
     * @param tipped_deg inclinaison, en degrés, à partir de laquelle il est renversé.
     */
    explicit LiftDetector(double tipped_deg = 45.0) : tipped_deg_(tipped_deg) {}

    /**
     * @brief Met à jour les deux états. À appeler régulièrement (20 fois par seconde ici).
     * @param now instant présent, fourni par l'appelant pour que les tests puissent le simuler.
     * @param moving l'IMU voit un mouvement.
     * @param tilt_deg angle avec la verticale, en degrés.
     * @param stopped l'ordre envoyé aux moteurs est nul.
     */
    void update(Time now, bool moving, double tilt_deg, bool stopped);

    /// @brief Porté ou déplacé à la main. @return vrai si c'est le cas ; toujours vrai si renversé.
    bool lifted() const { return lifted_; }
    /// @brief Trop penché ou renversé. @return vrai si c'est le cas.
    bool tipped() const { return tipped_; }

  private:
    /// @brief Mesure depuis combien de temps une condition est vraie sans interruption.
    struct Since {
        bool active = false; ///< La condition était vraie au dernier appel.
        Time start{};        ///< Instant où elle l'est devenue.
        /**
         * @brief Met à jour le chronomètre. Une seule valeur fausse le remet à zéro.
         * @param now instant présent.
         * @param condition valeur actuelle de la condition.
         * @param duration durée demandée.
         * @return vrai si la condition tient depuis au moins `duration`.
         */
        bool held(Time now, bool condition, std::chrono::milliseconds duration);
    };

    double tipped_deg_;   ///< Seuil d'inclinaison, en degrés.
    bool lifted_ = false; ///< Voir lifted().
    bool tipped_ = false; ///< Voir tipped().
    Since tilt_;          ///< Penché au-delà du seuil.
    Since stop_;          ///< Moteurs à l'arrêt.
    Since push_;          ///< Bouge malgré les moteurs arrêtés.
    Since rest_;          ///< Immobile et droit.
};

} // namespace robot

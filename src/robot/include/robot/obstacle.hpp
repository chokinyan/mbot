/**
 * @file obstacle.hpp
 * @brief Distance libre devant le rover, et vitesse permise. Sans ROS.
 */
#pragma once

#include "robot/motor/kinematics.hpp"

#include <vector>

namespace robot {

/// Du centre du rover au bout des roues, devant comme derrière (longueur totale : 600 mm).
inline constexpr double HALF_LENGTH_M = 0.30;
/// Du centre du rover au bout des axes de roue (largeur totale : 500 mm).
inline constexpr double HALF_WIDTH_M = 0.25;
/// Marge ajoutée de chaque côté.
inline constexpr double SIDE_MARGIN_M = 0.03;

/// @brief Un point vu par un capteur, depuis le centre du rover : x vers l'avant, y vers la gauche.
struct Point {
    double x; ///< Vers l'avant, en m.
    double y; ///< Vers la gauche, en m.
};

/**
 * @brief Ajoute ce que voit un ultrason.
 *
 * Il entend un obstacle dans un cône de 15° de chaque côté sans savoir où : on suppose qu'il occupe
 * toute la largeur du cône.
 *
 * @param[in,out] points liste à compléter.
 * @param sonar position du capteur.
 * @param backward vrai s'il regarde vers l'arrière.
 * @param distance_m distance mesurée ; rien n'est ajouté si elle est nulle (aucun obstacle).
 */
void addSonar(std::vector<Point> &points, Point sonar, bool backward, double distance_m);

/**
 * @brief Distance que le rover peut parcourir avant de toucher quelque chose.
 *
 * Avance le contour du rover le long de sa trajectoire, droite ou courbe, jusqu'au premier point
 * touché. Un mur longé de près ne compte donc pas, mais un obstacle dans le virage compte.
 * Les points à l'intérieur du rover (mât, câbles) sont ignorés.
 *
 * @param points obstacles.
 * @param drive ordre, déjà passé par motor::limit().
 * @param horizon_m distance maximale à examiner.
 * @return la distance en m, l'infini si rien n'est touché ou si le rover n'avance pas.
 */
double freeDistance(const std::vector<Point> &points, const motor::Drive &drive, double horizon_m);

/// @brief Ralentit le rover à l'approche d'un obstacle, puis l'arrête.
class ObstacleGuard {
  public:
    /// @brief Construit la protection. @param stop_distance_m espace gardé devant l'obstacle, en m.
    explicit ObstacleGuard(double stop_distance_m = 0.25) : stop_distance_m_(stop_distance_m) {}

    /**
     * @brief Limite un ordre selon les obstacles sur sa trajectoire.
     *
     * La vitesse permise est ce qui reste avant la distance d'arrêt, parcouru en 1 s. Le virage
     * garde son rayon, donc la trajectoire vérifiée est bien celle suivie.
     *
     * @param points obstacles vus par les capteurs.
     * @param drive ordre, déjà passé par motor::limit().
     * @return l'ordre permis, nul s'il faut s'arrêter.
     */
    motor::Drive apply(const std::vector<Point> &points, const motor::Drive &drive);

    /// @brief Arrêté par un obstacle au dernier apply(). @return vrai si c'est le cas.
    bool blocked() const { return blocked_; }
    /// @brief Distance libre au dernier apply(). @return des mètres, l'infini si rien n'est vu.
    double free() const { return free_m_; }

  private:
    double stop_distance_m_; ///< Espace gardé devant l'obstacle.
    double free_m_ = 0;      ///< Voir free().
    bool blocked_ = false;   ///< Voir blocked().
};

} // namespace robot

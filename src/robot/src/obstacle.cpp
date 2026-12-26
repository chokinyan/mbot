/**
 * @file obstacle.cpp
 * @brief Calcul de la distance libre et de la vitesse permise.
 */
#include "robot/obstacle.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot {

namespace {

constexpr double STEP_M = 0.02;        ///< Pas d'avance du contour.
constexpr double MAX_HORIZON_M = 3.0;  ///< Au-delà, un obstacle ne change rien.
constexpr double TIME_TO_STOP_S = 1.0; ///< Temps pour parcourir ce qui reste avant l'arrêt.
constexpr double MIN_SPEED_M_S = 0.05; ///< Plus lent, autant s'arrêter : les moteurs caleraient.
constexpr double RESTART_SPEED_M_S = 0.1; ///< Pour repartir : plus grand, sinon le rover hésite.
constexpr double INF = std::numeric_limits<double>::infinity(); ///< Rien sur la trajectoire.

/**
 * @brief Le point est-il dans le contour du rover ?
 * @param p point, depuis le centre du rover.
 * @param margin marge ajoutée de chaque côté, en m.
 * @return vrai s'il est dedans.
 */
bool inside(const Point &p, double margin) {
    return std::abs(p.x) < HALF_LENGTH_M && std::abs(p.y) < HALF_WIDTH_M + margin;
}

} // namespace

void addSonar(std::vector<Point> &points, Point sonar, bool backward, double distance_m) {
    if (distance_m <= 0)
        return;
    const double direction = backward ? -1.0 : 1.0;
    for (const double deg : {-15.0, -7.5, 0.0, 7.5, 15.0}) {
        const double angle = deg * M_PI / 180.0;
        points.push_back({sonar.x + direction * distance_m * std::cos(angle),
                          sonar.y + distance_m * std::sin(angle)});
    }
}

double freeDistance(const std::vector<Point> &points, const motor::Drive &drive, double horizon_m) {
    if (drive.v == 0)
        return INF;
    const double direction = drive.v > 0 ? 1.0 : -1.0;
    const double curvature = drive.omega / drive.v; // 1 / rayon du virage
    double nearest = INF;
    for (const Point &p : points) {
        if (inside(p, 0))
            continue; // une pièce du rover
        // Déjà dans la marge, par exemple un mur longé : seul un vrai contact compte
        const double margin = inside(p, SIDE_MARGIN_M) ? 0.0 : SIDE_MARGIN_M;
        const double end = std::min(horizon_m, nearest);
        for (int i = 1; i * STEP_M <= end; ++i) {
            // Place du rover après ce trajet, puis le point vu de là
            const double travelled = direction * i * STEP_M;
            const double heading = curvature * travelled;
            const bool straight = std::abs(curvature) < 1e-6;
            const double x = straight ? travelled : std::sin(heading) / curvature;
            const double y = straight ? 0.0 : (1.0 - std::cos(heading)) / curvature;
            const double dx = p.x - x, dy = p.y - y;
            const Point seen{dx * std::cos(heading) + dy * std::sin(heading),
                             dy * std::cos(heading) - dx * std::sin(heading)};
            if (inside(seen, margin)) {
                nearest = (i - 1) * STEP_M; // la dernière place sans contact
                break;
            }
        }
    }
    return nearest;
}

motor::Drive ObstacleGuard::apply(const std::vector<Point> &points, const motor::Drive &drive) {
    const double horizon =
        std::min(MAX_HORIZON_M, stop_distance_m_ + std::abs(drive.v) * TIME_TO_STOP_S + 0.5);
    free_m_ = freeDistance(points, drive, horizon);
    const double allowed = (free_m_ - stop_distance_m_) / TIME_TO_STOP_S;
    blocked_ = allowed < (blocked_ ? RESTART_SPEED_M_S : MIN_SPEED_M_S);
    if (blocked_)
        return {};
    return allowed < std::abs(drive.v) ? motor::limit(drive, allowed) : drive;
}

} // namespace robot

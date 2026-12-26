/**
 * @file kinematics.cpp
 * @brief Calcul de la vitesse et de l'angle des roues.
 */
#include "robot/motor/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace robot::motor {

Drive limit(const Drive &drive, double max_speed) {
    if (!std::isfinite(drive.v) || !std::isfinite(drive.omega))
        return {};
    Drive out;
    out.v = std::clamp(drive.v, -max_speed, max_speed);
    if (out.v == 0)
        return {};
    // Sur un cercle de rayon R : v = omega * R. Ralentir ne doit pas resserrer le virage
    const double max_omega = std::abs(out.v) / MIN_TURN_RADIUS_M;
    out.omega = std::clamp(drive.omega * out.v / drive.v, -max_omega, max_omega);
    return out;
}

WheelTargets wheelTargets(const Drive &drive) {
    WheelTargets out;
    for (size_t i = 0; i < WHEELS.size(); ++i) {
        const Wheel &wheel = WHEELS[i];
        // Vitesse du sol sous ce point du rover, vers l'avant et vers la gauche
        const double vx = drive.v - drive.omega * wheel.y, vy = drive.omega * wheel.x;
        if (!wheel.steerable) {
            out.speed[i] = vx;
            continue;
        }
        double angle = std::atan2(vy, vx);
        if (angle > M_PI_2) // marche arrière : la roue garde son cap et tourne à l'envers
            angle -= M_PI;
        else if (angle < -M_PI_2)
            angle += M_PI;
        // La roue est à côté de son pivot : elle parcourt un cercle un peu plus grand ou plus petit
        const double side = wheel.y > 0 ? 1.0 : -1.0;
        out.speed[i] =
            vx * std::cos(angle) + vy * std::sin(angle) - drive.omega * side * WHEEL_OFFSET_M;
        out.angle_deg[i] = std::clamp(angle * 180.0 / M_PI, -MAX_STEER_DEG, MAX_STEER_DEG);
    }
    return out;
}

} // namespace robot::motor

/**
 * @file odometry.hpp
 * @brief Position estimée du rover, d'après les roues et l'IMU.
 */
#pragma once

#include <cmath>
#include <optional>

/// @brief La cartographie : seul paquet qui utilise les types standards de ROS.
namespace robot_mapping {

/**
 * @brief Position estimée du rover depuis le démarrage. Sans ROS, donc testable seule.
 *
 * La distance vient des roues du milieu, le cap vient de l'IMU (ou des roues si elle est muette).
 * L'erreur grandit avec le temps, c'est normal : slam_toolbox la corrige avec le lidar.
 *
 * Repère : x vers l'avant et y vers la gauche au démarrage. Angles en radians, + = gauche.
 */
class Odometry {
  public:
    static constexpr double TRACK_M = 0.456; ///< Écart entre les deux roues du milieu

    /**
     * @brief Donne le cap de l'IMU. Seules les variations comptent.
     *
     * Le premier cap reçu sert de point de départ, et de même quand `reference` change : l'IMU a
     * redémarré, son cap a sauté sans que le rover ait tourné.
     *
     * @param yaw cap, en radians.
     * @param reference origine de ce cap (Imu::yaw_reference).
     */
    void imuYaw(double yaw, int reference = 0) {
        if (last_imu_yaw_ && reference == reference_)
            yaw_ = wrap(yaw_ + wrap(yaw - *last_imu_yaw_));
        last_imu_yaw_ = yaw;
        reference_ = reference;
    }
    /// @brief Signale que l'IMU est muette : le cap vient des roues jusqu'au prochain imuYaw().
    void imuLost() { last_imu_yaw_.reset(); }

    /**
     * @brief Avance la position d'après les deux roues du milieu, les seules qui ne braquent pas.
     * @param left vitesse de la roue gauche, en m/s.
     * @param right vitesse de la roue droite, en m/s.
     * @param dt durée, en secondes.
     */
    void wheels(double left, double right, double dt) {
        const double turn = last_imu_yaw_ ? 0.0 : (right - left) / TRACK_M * dt; // IMU prioritaire
        const double distance = (left + right) / 2.0 * dt, heading = yaw_ + turn / 2.0;
        x_ += distance * std::cos(heading);
        y_ += distance * std::sin(heading);
        yaw_ = wrap(yaw_ + turn);
    }

    /// @brief Position vers l'avant. @return des mètres.
    double x() const { return x_; }
    /// @brief Position vers la gauche. @return des mètres.
    double y() const { return y_; }
    /// @brief Cap. @return des radians, entre -pi et pi.
    double yaw() const { return yaw_; }

  private:
    /// @brief Ramène un angle entre -pi et pi. @param angle en radians. @return le même angle,
    /// ramené.
    static double wrap(double angle) { return std::remainder(angle, 2.0 * M_PI); }

    double x_ = 0;                       ///< Voir x().
    double y_ = 0;                       ///< Voir y().
    double yaw_ = 0;                     ///< Voir yaw().
    std::optional<double> last_imu_yaw_; ///< Dernier cap de l'IMU, vide si elle est muette.
    int reference_ = 0;                  ///< Origine de last_imu_yaw_.
};

} // namespace robot_mapping

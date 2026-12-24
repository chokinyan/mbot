#pragma once

#include <cmath>
#include <optional>

// Position estimée du rover depuis le démarrage. Sans ROS.
// Repère : x avant, y gauche, angles en radians, + = gauche.
namespace robot_mapping {

class Odometry {
  public:
    static constexpr double TRACK_M = 0.456; // écart entre les deux roues du milieu

    // Cap absolu de l'IMU. Seules les variations comptent.
    // Après une coupure, appeler imuLost() : le premier cap reçu sert de nouvelle référence.
    void imuYaw(double yaw) {
        if (last_imu_yaw_)
            yaw_ = wrap(yaw_ + wrap(yaw - *last_imu_yaw_));
        last_imu_yaw_ = yaw;
    }
    void imuLost() { last_imu_yaw_.reset(); }

    // Vitesse (m/s) des deux roues du milieu, les seules qui ne braquent pas, pendant dt secondes.
    void wheels(double left, double right, double dt) {
        const double turn = last_imu_yaw_ ? 0.0 : (right - left) / TRACK_M * dt; // IMU prioritaire
        const double distance = (left + right) / 2.0 * dt, heading = yaw_ + turn / 2.0;
        x_ += distance * std::cos(heading);
        y_ += distance * std::sin(heading);
        yaw_ = wrap(yaw_ + turn);
    }

    double x() const { return x_; }
    double y() const { return y_; }
    double yaw() const { return yaw_; }

  private:
    static double wrap(double angle) { return std::remainder(angle, 2.0 * M_PI); }

    double x_ = 0, y_ = 0, yaw_ = 0;
    std::optional<double> last_imu_yaw_;
};

} // namespace robot_mapping

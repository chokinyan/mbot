/**
 * @file imu_math.hpp
 * @brief Petits calculs sur l'orientation d'un `sensor_msgs/Imu`.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include <geometry_msgs/msg/quaternion.hpp>

namespace robot {

/// @brief Ce que l'accéléromètre mesure à l'arrêt, dans les axes de l'IMU : 9,81 vers le haut.
/// @param q orientation. @return x, y, z en m/s².
inline std::array<double, 3> gravity(const geometry_msgs::msg::Quaternion &q) {
    constexpr double G = 9.80665;
    return {G * 2 * (q.x * q.z - q.w * q.y), G * 2 * (q.y * q.z + q.w * q.x),
            G * (1 - 2 * (q.x * q.x + q.y * q.y))};
}

/// @brief Angle avec la verticale. @param q orientation.
/// @return des degrés, 0 = à plat, 180 = sur le dos.
inline double tiltDegrees(const geometry_msgs::msg::Quaternion &q) {
    return std::acos(std::clamp(1 - 2 * (q.x * q.x + q.y * q.y), -1.0, 1.0)) * 180.0 / M_PI;
}

} // namespace robot

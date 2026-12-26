/**
 * @file node.hpp
 * @brief Noms des topics et constantes partagés par tous les nœuds.
 *
 * Un topic est relié par son nom : si deux nœuds l'écrivent différemment, ils ne se parlent pas et
 * ROS ne signale rien. D'où ce fichier unique, à utiliser partout à la place des chaînes en dur.
 */
#pragma once

#include <array>
#include <cstddef>
#include <string>

/// @brief Tout le programme du rover. Les nœuds généraux sont ici, les autres dans des
/// sous-espaces.
namespace robot {

inline constexpr int ULTRASON_NUMBERS =
    3; ///< Nombre d'ultrasons : UL1 avant gauche, UL2 avant droite, UL3 arrière.

/** @name Ordres
 *  Chemin : debug_cmd -> main -> motor_cmd -> motor -> speed et angular -> Mega.
 *  @{ */
/// geometry_msgs/Twist : ordres venant de l'extérieur. linear.x en m/s, angular.z en rad/s.
inline constexpr const char *DEBUG_CMD_TOPIC = "debug_cmd";
/// geometry_msgs/Twist : ordres validés par main.
inline constexpr const char *MOTOR_CMD_TOPIC = "motor_cmd";
/// sensor_msgs/JointState : vitesse demandée aux 6 roues, `velocity` en rad/s.
inline constexpr const char *SPEED_TOPIC = "speed";
/// sensor_msgs/JointState : angle demandé aux 4 roues directrices, `position` en rad.
inline constexpr const char *ANGULAR_TOPIC = "angular";
/** @} */

/** @name Mesures
 *  Un appareil absent ne publie rien : le silence veut dire « pas de mesure ».
 *  @{ */
inline constexpr const char *IMU_TOPIC = "imu";   ///< sensor_msgs/Imu, 50 Hz. Lue par main.
inline constexpr const char *IMU2_TOPIC = "imu2"; ///< Pareil, pour la 2e IMU si elle est activée.
/// Ajouté au nom de l'IMU. std_msgs/UInt8 : précision, 0 (inutilisable) à 3 (haute).
inline constexpr const char *IMU_ACCURACY_SUFFIX = "_accuracy";
/// Ajouté au nom de l'IMU. std_msgs/String : une détection en clair (tape, secousse...).
inline constexpr const char *IMU_EVENT_SUFFIX = "_event";
inline constexpr const char *LIDAR_TOPIC = "lidar"; ///< sensor_msgs/LaserScan : un tour complet.
/// sensor_msgs/Range : une distance. `header.frame_id` dit quel ultrason, voir #UL_FRAMES.
inline constexpr const char *UL_TOPIC = "ul";
/// sensor_msgs/JointState : vitesse mesurée des 6 roues, `velocity` en rad/s.
inline constexpr const char *ENCODER_TOPIC = "encoder";
/// sensor_msgs/JointState : les 6 roues et les 4 directions ensemble, 20 Hz.
inline constexpr const char *MOTOR_TOPIC = "motor";
/** @} */

/** @name États, pour observer
 *  @{ */
inline constexpr const char *SENSOR_TOPIC = "sensor"; ///< DiagnosticArray : les capteurs.
inline constexpr const char *MAIN_TOPIC = "main";     ///< DiagnosticArray : état général.
inline constexpr const char *DEBUG_TOPIC = "debug";   ///< std_msgs/String : tout le trafic.
/** @} */

/** @name Repères
 *  @{ */
inline constexpr const char *BASE_FRAME = "base_link";   ///< Centre du rover, au sol.
/// Ajouté au nom de l'IMU : imu_link, imu2_link.
inline constexpr const char *IMU_FRAME_SUFFIX = "_link";
inline constexpr const char *LASER_FRAME = "laser_link"; ///< Le lidar, placé par /tf_static.
/// UL1 avant gauche, UL2 avant droite, UL3 arrière.
inline constexpr std::array<const char *, ULTRASON_NUMBERS> UL_FRAMES{"ul1_link", "ul2_link",
                                                                      "ul3_link"};
/** @} */

/// @brief Place d'un ultrason dans #UL_FRAMES. @param frame son repère.
/// @return 0 à 2, ou ULTRASON_NUMBERS s'il est inconnu.
inline std::size_t ulIndex(const std::string &frame) {
    std::size_t i = 0;
    while (i < UL_FRAMES.size() && frame != UL_FRAMES[i])
        ++i;
    return i;
}

/// Abréviations des roues qui braquent (avant/arrière, gauche/droite). Même noms dans WHEELS.
inline constexpr std::array<const char *, 4> ROTATABLE_MOTOR{"FL", "FR", "BL", "BR"};
/// Abréviations des roues du milieu, sans servo.
inline constexpr std::array<const char *, 2> STABLE_MOTOR{"ML", "MR"};

} // namespace robot

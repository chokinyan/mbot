/**
 * @file node.hpp
 * @brief Noms des topics et constantes partagés par tous les nœuds.
 *
 * Un topic est relié par son nom : si deux nœuds l'écrivent différemment, ils ne se parlent pas et
 * ROS ne signale rien. D'où ce fichier unique, à utiliser partout à la place des chaînes en dur.
 */
#pragma once

#include <array>

/// @brief Tout le programme du rover. Les nœuds généraux sont ici, les autres dans des sous-espaces.
namespace robot {

inline constexpr int ULTRASON_NUMBERS = 3; ///< Nombre d'ultrasons : UL1, UL2 (avant), UL3 (arrière).

/** @name Ordres
 *  Chemin : debug_cmd -> main -> motor_cmd -> motor -> speed et angular -> Mega.
 *  @{ */
inline constexpr const char *DEBUG_CMD_TOPIC = "debug_cmd"; ///< DriveCmd : ordres venant de l'extérieur.
inline constexpr const char *MOTOR_CMD_TOPIC = "motor_cmd"; ///< DriveCmd : ordres validés par main.
inline constexpr const char *SPEED_TOPIC = "speed";         ///< MotorState : vitesse d'une roue.
inline constexpr const char *ANGULAR_TOPIC = "angular";     ///< MotorState : angle d'une roue directrice.
/** @} */

/** @name Mesures
 *  Chemins : imu, lidar et ul -> sensor -> main ; encoder -> motor -> main.
 *  @{ */
inline constexpr const char *IMU_TOPIC = "imu";               ///< Imu : orientation, 50 Hz.
inline constexpr const char *IMU_MOTION_TOPIC = "imu_motion"; ///< ImuMotion : rotation, accélération, 50 Hz.
inline constexpr const char *IMU_EVENT_TOPIC = "imu_event";   ///< ImuEvent : une détection (tape, secousse...).
inline constexpr const char *LIDAR_TOPIC = "lidar";           ///< Lidar : un tour complet.
inline constexpr const char *UL_TOPIC = "ul";                 ///< UltraSon : une distance.
inline constexpr const char *ENCODER_TOPIC = "encoder";       ///< Encoder : mesure d'une roue.
inline constexpr const char *SENSOR_TOPIC = "sensor";         ///< Sensors : résumé des capteurs, 20 Hz.
inline constexpr const char *MOTOR_TOPIC = "motor";           ///< Motors : résumé des 6 roues, 20 Hz.
inline constexpr const char *MAIN_TOPIC = "main";             ///< RoverState : état général, 20 Hz.
/** @} */

/// Tout le trafic en texte, pour observer.
inline constexpr const char *DEBUG_TOPIC = "debug";

/// Abréviations des roues qui braquent (avant/arrière, gauche/droite). Non utilisé pour l'instant.
inline constexpr std::array<const char *, 4> ROTATABLE_MOTOR{"FL", "FR", "BL", "BR"};
/// Abréviations des roues du milieu, sans servo. Non utilisé pour l'instant.
inline constexpr std::array<const char *, 2> STABLE_MOTOR{"ML", "MR"};

} // namespace robot

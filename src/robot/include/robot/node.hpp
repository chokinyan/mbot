#pragma once

#include <array>

namespace robot {

inline constexpr int ULTRASON_NUMBERS = 3;

// Ordres : debug -> main -> motor -> speed / angular
inline constexpr const char *DEBUG_CMD_TOPIC = "debug_cmd";
inline constexpr const char *MOTOR_CMD_TOPIC = "motor_cmd";
inline constexpr const char *SPEED_TOPIC = "speed";
inline constexpr const char *ANGULAR_TOPIC = "angular";

// Mesures : imu / lidar / ul -> sensor -> main, encoder -> motor -> main
inline constexpr const char *IMU_TOPIC = "imu";
inline constexpr const char *IMU_MOTION_TOPIC = "imu_motion";
inline constexpr const char *IMU_EVENT_TOPIC = "imu_event";
inline constexpr const char *LIDAR_TOPIC = "lidar";
inline constexpr const char *UL_TOPIC = "ul";
inline constexpr const char *ENCODER_TOPIC = "encoder";
inline constexpr const char *SENSOR_TOPIC = "sensor";
inline constexpr const char *MOTOR_TOPIC = "motor";
inline constexpr const char *MAIN_TOPIC = "main";

// Tout le trafic, en texte
inline constexpr const char *DEBUG_TOPIC = "debug";

inline constexpr std::array<const char *, 4> ROTATABLE_MOTOR{"FL", "FR", "BL", "BR"};
inline constexpr std::array<const char *, 2> STABLE_MOTOR{"ML", "MR"};

} // namespace robot

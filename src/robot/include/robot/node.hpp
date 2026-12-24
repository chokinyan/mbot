#pragma once

#include <array>

namespace robot {

inline constexpr int ULTRASON_NUMBERS = 3;

inline constexpr const char *MOTOR_CMD_TOPIC = "motor_cmd";
inline constexpr const char *SPEED_TOPIC = "speed";
inline constexpr std::array<const char *, 3> MOTOR_TOPICS{SPEED_TOPIC, "angular", "encoder"};
inline constexpr const char *IMU_TOPIC = "imu";
inline constexpr const char *LIDAR_TOPIC = "lidar";
inline constexpr std::array<const char *, 3> SENSOR_TOPICS{IMU_TOPIC, LIDAR_TOPIC, "ultrason"};

inline constexpr std::array<const char *, 4> ROTATABLE_MOTOR{"FL", "FR", "BL", "BR"};
inline constexpr std::array<const char *, 2> STABLE_MOTOR{"ML", "MR"};

} // namespace robot

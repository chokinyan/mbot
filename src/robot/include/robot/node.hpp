#pragma once

#include <array>

namespace robot {

inline constexpr int ULTRASON_NUMBERS = 3;

inline constexpr const char *MOTOR_CMD_TOPIC = "motor_cmd";
inline constexpr std::array<const char *, 3> MOTOR_TOPICS{"speed", "angular", "encoder"};
inline constexpr std::array<const char *, 3> SENSOR_TOPICS{"imu", "lidar", "ultrason"};

inline constexpr std::array<const char *, 4> ROTATABLE_MOTOR{"FL", "FR", "BL", "BR"};
inline constexpr std::array<const char *, 2> STABLE_MOTOR{"ML", "MR"};

} // namespace robot

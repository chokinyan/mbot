#pragma once

#include <chrono>

namespace robot {

// Déduit si le rover est porté ou renversé. Sans ROS.
//   renversé : penché de plus de tipped_deg
//   porté    : renversé, ou bien il bouge alors que ses moteurs sont à l'arrêt
// « Porté » ne s'efface qu'une fois le rover resté immobile et droit.
class LiftDetector {
  public:
    using Time = std::chrono::steady_clock::time_point;

    explicit LiftDetector(double tipped_deg = 45.0) : tipped_deg_(tipped_deg) {}

    // moving, tilt_deg : mesures de l'IMU ; stopped : l'ordre envoyé aux moteurs est nul.
    void update(Time now, bool moving, double tilt_deg, bool stopped);

    bool lifted() const { return lifted_; }
    bool tipped() const { return tipped_; }

  private:
    // Depuis combien de temps une condition est vraie sans interruption
    struct Since {
        bool active = false;
        Time start{};
        bool held(Time now, bool condition, std::chrono::milliseconds duration);
    };

    double tipped_deg_;
    bool lifted_ = false, tipped_ = false;
    Since tilt_, stop_, push_, rest_;
};

} // namespace robot

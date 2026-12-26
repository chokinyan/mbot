/**
 * @file lift.cpp
 * @brief Calcul de « porté » et « renversé ».
 */
#include "robot/lift.hpp"

using namespace std::chrono_literals;

namespace robot {

bool LiftDetector::Since::held(Time now, bool condition, std::chrono::milliseconds duration) {
    if (condition && !active)
        start = now;
    active = condition;
    return active && now - start >= duration;
}

void LiftDetector::update(Time now, bool moving, double tilt_deg, bool stopped) {
    // 5 degrés d'écart entre l'entrée et la sortie, pour ne pas hésiter autour du seuil
    const bool leaning = tilt_deg > (tipped_ ? tipped_deg_ - 5.0 : tipped_deg_);
    tipped_ = tilt_.held(now, leaning, 300ms) || (tipped_ && leaning);

    // 1,5 s : le temps que le rover finisse de freiner et de se balancer
    const bool halted = stop_.held(now, stopped, 1500ms);
    const bool pushed = push_.held(now, halted && moving, 500ms);
    const bool at_rest = rest_.held(now, !moving && !tipped_, 2000ms);

    if (tipped_ || pushed)
        lifted_ = true;
    else if (at_rest)
        lifted_ = false;
}

} // namespace robot

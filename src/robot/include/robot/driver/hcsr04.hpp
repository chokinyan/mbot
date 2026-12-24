#pragma once

#include <cstdint>
#include <string>

// Ultrason HC-SR04 sur deux GPIO du Pi, par l'interface /dev/gpiochip du noyau. Sans ROS.
// ATTENTION : Echo sort en 5 V, il faut un pont diviseur avant le GPIO (3,3 V maximum).
namespace robot::driver {

class HcSr04 {
  public:
    HcSr04() = default;
    ~HcSr04();
    HcSr04(const HcSr04 &) = delete;
    HcSr04 &operator=(const HcSr04 &) = delete;

    // trig et echo : numéros GPIO (BCM), pas les numéros de broche
    bool begin(const std::string &chip, unsigned trig, unsigned echo);
    void end();
    bool isOpen() const { return trig_fd_ >= 0 && echo_fd_ >= 0; }

    // Une mesure (60 ms au plus). distance_mm = 0 : aucun obstacle à portée.
    // Faux si le capteur ne répond pas du tout ou si le GPIO est inutilisable.
    bool measure(uint32_t &distance_mm);
    const std::string &error() const { return error_; }

    // Durée d'Echo -> distance. 0 hors de la portée du capteur (2 cm à 4 m).
    static uint32_t toMillimetres(uint64_t echo_ns);

  private:
    bool fail(const std::string &message);
    bool setTrigger(bool high);

    int trig_fd_ = -1, echo_fd_ = -1;
    std::string error_;
};

} // namespace robot::driver

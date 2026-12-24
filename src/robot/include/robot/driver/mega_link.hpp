#pragma once

#include "robot/driver/mega_protocol.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// Liaison UART avec l'Arduino Mega, sans ROS.
namespace robot::driver {

// Trame complète prête à envoyer.
std::vector<uint8_t> megaFrame(uint8_t type, const void *data, uint8_t size);

// Retrouve les MegaState dans le flux d'octets. Aucun accès matériel.
class MegaDecoder {
  public:
    void feed(const uint8_t *data, size_t n);
    bool take(MegaState &out); // dernier état reçu, une seule fois
    uint32_t badChecksums() const { return bad_checksums_; }

  private:
    std::vector<uint8_t> buffer_;
    MegaState state_{};
    bool ready_ = false;
    uint32_t bad_checksums_ = 0;
};

// Seul propriétaire du port série : speed, angular et encoder passent tous par lui.
class MegaLink {
  public:
    // servo_ids : ID de la roue pilotée par S1, S2, S3, S4
    MegaLink(std::string port, unsigned baudrate, std::array<int, 4> servo_ids);
    ~MegaLink(); // envoie un arrêt puis ferme le port
    MegaLink(const MegaLink &) = delete;
    MegaLink &operator=(const MegaLink &) = delete;

    // id = 1 à 6. Une consigne vit 300 ms : si l'une des 6 n'est plus répétée, tout s'arrête.
    void setSpeed(int id, double speed_m_s);
    void setAngle(int id, double angle_deg);

    // Dernier état du Mega. Faux s'il n'a rien envoyé depuis 500 ms.
    bool state(MegaState &out) const;
    std::string error() const; // vide si le port est ouvert

  private:
    using Clock = std::chrono::steady_clock;

    void run();
    bool open();
    void close();
    bool receive(int timeout_ms);
    bool send(const MegaCmd &cmd);
    MegaCmd command() const;
    void setError(const std::string &message);

    const std::string port_;
    const unsigned baudrate_;
    const std::array<int, 4> servo_ids_;

    int fd_ = -1; // utilisé par le thread seulement
    MegaDecoder decoder_;

    mutable std::mutex mutex_; // protège ce qui suit
    std::array<double, 6> speed_{}, angle_deg_{};
    std::array<Clock::time_point, 6> speed_time_{};
    MegaState state_{};
    Clock::time_point state_time_{};
    std::string error_ = "port pas encore ouvert";

    std::atomic<bool> stop_{false};
    std::thread thread_;
};

} // namespace robot::driver

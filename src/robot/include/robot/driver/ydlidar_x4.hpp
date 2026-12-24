#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// Driver série du YDLIDAR X4, sans ROS. Voir doc/LIDAR_YDLIDAR_X4.md.
namespace robot::driver {

struct LidarPoint {
    float angle_deg;  // [0 ; 360[, 0 = avant du lidar, sens ANTIHORAIRE (convention ROS)
    float distance_m; // toujours > 0
};

struct LidarScan {
    std::vector<LidarPoint> points; // un tour complet, mesures valides seulement
    float frequency_hz = 0;         // vitesse de rotation
};

struct LidarStats {
    uint32_t packets = 0, bad_checksums = 0, scans = 0;
};

// Retrouve les paquets dans le flux d'octets et assemble les tours. Aucun accès matériel.
class X4Decoder {
  public:
    void feed(const uint8_t *data, size_t n);
    bool take(LidarScan &out); // dernier tour complet, une seule fois
    void reset();
    const LidarStats &stats() const { return stats_; }

  private:
    void onPacket(const uint8_t *p);
    void finishScan();

    std::vector<uint8_t> buffer_;
    LidarScan current_, complete_;
    bool started_ = false, ready_ = false; // started_ : premier début de tour vu
    std::chrono::steady_clock::time_point scan_start_{};
    LidarStats stats_;
};

class YdlidarX4 {
  public:
    YdlidarX4() = default;
    ~YdlidarX4();
    YdlidarX4(const YdlidarX4 &) = delete;
    YdlidarX4 &operator=(const YdlidarX4 &) = delete;

    // Ouvre le port, lance le moteur et le scan, attend le premier paquet valide (4 s au plus).
    bool begin(const std::string &port, unsigned baudrate = 128000);
    void end(); // arrête le scan et le moteur

    // Attend des octets (timeout_ms au plus) et les décode. Faux si le lidar est débranché.
    bool poll(int timeout_ms);
    bool take(LidarScan &out) { return decoder_.take(out); }
    // Temps écoulé depuis le dernier paquet valide.
    double secondsSincePacket() const;

    const LidarStats &stats() const { return decoder_.stats(); }
    const std::string &error() const { return error_; }

  private:
    bool fail(const std::string &message);
    bool configure(unsigned baudrate);
    bool command(uint8_t code);
    void setMotor(bool on);

    int fd_ = -1;
    X4Decoder decoder_;
    std::chrono::steady_clock::time_point last_packet_{};
    std::string error_;
};

} // namespace robot::driver

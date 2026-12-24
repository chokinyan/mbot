#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// Driver I2C du BNO08x (protocole SHTP / SH-2), sans ROS. Voir doc/IMU_BNO08X.md.
// Toutes les fonctions peuvent attendre le capteur : à utiliser depuis un thread dédié.
namespace robot::driver {

struct Orientation {
    double qx = 0, qy = 0, qz = 0, qw = 1;             // quaternion normalisé
    double roll_deg = 0, pitch_deg = 0, yaw_deg = 0;   // convention ROS (Z-Y-X)
    uint8_t accuracy = 0;                              // 0 (inutilisable) à 3 (haute)
    int64_t offset_us = 0;                             // heure de mesure = réception + offset_us
    std::chrono::steady_clock::time_point received{};
};

struct ImuStats {
    uint32_t packets = 0, lost_reports = 0, bad_reports = 0, unknown_reports = 0;
    uint32_t bus_errors = 0, resets = 0;
};

// Quaternion -> angles en radians, ordre Z-Y-X.
void quaternionToEuler(double w, double x, double y, double z, double &roll, double &pitch,
                       double &yaw);

class Bno08x {
  public:
    static constexpr uint8_t ROTATION_VECTOR = 0x05;      // avec magnétomètre : cap absolu
    static constexpr uint8_t GAME_ROTATION_VECTOR = 0x08; // sans magnétomètre : cap relatif

    Bno08x() = default;
    virtual ~Bno08x();
    Bno08x(const Bno08x &) = delete;
    Bno08x &operator=(const Bno08x &) = delete;

    // Ouvre le bus, redémarre le capteur, active le rapport et attend la première mesure.
    bool begin(const std::string &device, int address, uint8_t report = ROTATION_VECTOR,
               uint32_t interval_us = 20000);
    void end();

    // Lit tout ce qui est disponible. Faux si le bus est en erreur depuis trop longtemps.
    bool poll();
    // Donne la dernière mesure, une seule fois par nouvelle mesure.
    bool take(Orientation &out);
    // Temps écoulé depuis la dernière mesure (ou depuis begin()).
    double secondsSinceMeasure() const;

    const ImuStats &stats() const { return stats_; }
    const std::string &error() const { return error_; }

  protected:
    // Accès au bus, remplaçables par un capteur simulé dans les tests.
    virtual bool busOpen(const std::string &device, int address);
    virtual void busClose();
    virtual bool busRead(uint8_t *data, size_t n);
    virtual bool busWrite(const uint8_t *data, size_t n);

  private:
    struct Packet {
        uint8_t channel = 0;
        std::vector<uint8_t> payload; // sans l'en-tête de 4 octets
    };
    enum class Read { Packet, Nothing, Error };

    bool fail(const std::string &message);
    bool send(uint8_t channel, const uint8_t *payload, size_t n);
    Read receive(Packet &p);
    bool enableReport();
    template <typename Done> bool waitFor(int timeout_ms, Done done);
    void handle(const Packet &p);
    void parseReports(const std::vector<uint8_t> &data);
    void onQuaternion(const uint8_t *r, int64_t reference);

    int fd_ = -1;
    uint8_t report_ = ROTATION_VECTOR;
    uint32_t interval_us_ = 20000;
    uint8_t seq_out_[8] = {};
    uint8_t last_report_seq_ = 0;
    bool report_seq_ok_ = false;
    bool running_ = false, reset_done_ = false, needs_enable_ = false, fresh_ = false;
    int errors_in_a_row_ = 0;
    std::chrono::steady_clock::time_point first_error_{}, last_measure_{};
    Orientation orientation_;
    ImuStats stats_;
    std::string error_;
    std::vector<uint8_t> buffer_;
};

} // namespace robot::driver

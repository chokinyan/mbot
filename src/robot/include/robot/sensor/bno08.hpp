#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

using namespace std;

namespace bno {
enum { CH_EXEC = 1, CH_CONTROL, CH_INPUT };

// Channel 1
constexpr uint8_t EXEC_CMD_RESET = 0x01;
constexpr uint8_t EXEC_RESP_CMD_RESET = 0x01;

// Channel 2
constexpr uint8_t ID_PRODUCT_REQ = 0xF9;
constexpr uint8_t ID_PRODUCT_RESP = 0xF8;
constexpr uint8_t ID_SET_FEATURE = 0xFD;

// ---- Canal 3 -------------------------------------------------------------------------
constexpr uint8_t ID_BASE_TIMESTAMP = 0xFB;
constexpr uint8_t ID_TIMESTAMP_REBASE = 0xFA;
constexpr uint8_t ID_ROTATION_VECTOR = 0x05;      // avec magnétomètre (cap absolu)
constexpr uint8_t ID_GAME_ROTATION_VECTOR = 0x08; // sans magnétomètre

constexpr size_t MAX_TRANSFER = 1024; // taille max d'un paquet reçu (valeur de la lib officielle)

inline size_t reportLength(uint8_t id);
inline void toEuler(double r, double i, double j, double k, double &roll, double &pitch,
                    double &yaw);

struct Packet {
    uint8_t channel = 0;
    uint8_t seq = 0;
    vector<uint8_t> payload;
};

struct Orientation {
    double qi = 0, qj = 0, qk = 0, qr = 1;
    double roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
    uint8_t accurary = 0;
    double accurary_rad = 0;
    int64_t offset_us = 0;

    chrono::steady_clock::time_point received{};
    bool valid = false;
};

struct ProductId {
    uint8_t reset_cause, sw_major = 0, sw_minor = 0;
    uint32_t part_number = 0, build = 0;
    uint16_t patch = 0;
};

struct Stats {
    uint32_t packets = 0, lost_packets = 0, lost_reports = 0, bad_reports = 0;
    uint32_t unknown_reports = 0, bus_errors = 0, resets = 0;
};

class Bno08x {
  public:
    ~Bno08x();
    bool begin(const char *dev, int address, uint32_t interval_us = 20000,
               uint8_t report = ID_ROTATION_VECTOR);
    void end();

    bool isOpen();

    bool poll();

    bool take(Orientation &out);

    bool stale(double max_age_s);

    bool queryProductId(ProductId &out);

    const Stats &stats();
    const string &error();
};

} // namespace bno
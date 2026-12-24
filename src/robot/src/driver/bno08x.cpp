#include "robot/driver/bno08x.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <thread>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace robot::driver {

namespace {

constexpr uint8_t CH_EXEC = 1, CH_CONTROL = 2, CH_INPUT = 3;
constexpr uint8_t EXEC_RESET = 0x01, EXEC_RESET_COMPLETE = 0x01;
constexpr uint8_t ID_SET_FEATURE = 0xFD, ID_BASE_TIMESTAMP = 0xFB, ID_TIMESTAMP_REBASE = 0xFA;
constexpr size_t MAX_RECEIVE = 1024, MAX_SEND = 128; // valeurs de la bibliothèque Ceva

uint16_t u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
int16_t s16(const uint8_t *p) { return static_cast<int16_t>(u16(p)); }
int32_t s32(const uint8_t *p) {
    return static_cast<int32_t>(static_cast<uint32_t>(u16(p)) |
                                (static_cast<uint32_t>(u16(p + 2)) << 16));
}

// Longueur de chaque rapport, 0 = inconnu.
size_t reportLength(uint8_t id) {
    switch (id) {
    case ID_BASE_TIMESTAMP:
    case ID_TIMESTAMP_REBASE:
        return 5;
    case 0x01: // accéléromètre
    case 0x02: // gyroscope
    case 0x03: // magnétomètre
    case 0x04: // accélération linéaire
    case 0x06: // gravité
        return 10;
    case Bno08x::GAME_ROTATION_VECTOR:
        return 12;
    case Bno08x::ROTATION_VECTOR:
    case 0x09: // rotation géomagnétique
        return 14;
    case 0x07: // gyroscope non calibré
        return 16;
    default:
        return 0;
    }
}

} // namespace

void quaternionToEuler(double w, double x, double y, double z, double &roll, double &pitch,
                       double &yaw) {
    roll = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    pitch = std::asin(std::clamp(2 * (w * y - z * x), -1.0, 1.0));
    yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

Bno08x::~Bno08x() {
    if (fd_ >= 0)
        ::close(fd_);
}

// ---- Bus ------------------------------------------------------------------------------

bool Bno08x::busOpen(const std::string &device, int address) {
    fd_ = ::open(device.c_str(), O_RDWR | O_CLOEXEC);
    return fd_ >= 0 && ::ioctl(fd_, I2C_SLAVE, address) >= 0;
}

void Bno08x::busClose() {
    if (fd_ >= 0)
        ::close(fd_);
    fd_ = -1;
}

bool Bno08x::busRead(uint8_t *data, size_t n) {
    return ::read(fd_, data, n) == static_cast<ssize_t>(n);
}

bool Bno08x::busWrite(const uint8_t *data, size_t n) {
    return ::write(fd_, data, n) == static_cast<ssize_t>(n);
}

// ---- Utilisation ----------------------------------------------------------------------

bool Bno08x::begin(const std::string &device, int address, uint8_t report, uint32_t interval_us) {
    end();
    report_ = report;
    interval_us_ = interval_us;
    if (!busOpen(device, address))
        return fail("ouverture de " + device + " : " + std::strerror(errno));

    const uint8_t reset = EXEC_RESET;
    if (!send(CH_EXEC, &reset, 1))
        return fail(std::string("le capteur ne répond pas : ") + std::strerror(errno));
    if (!waitFor(1500, [this] { return reset_done_; }))
        return fail("pas de « reset terminé » reçu");
    waitFor(50, [] { return false; }); // vider les messages de démarrage

    if (!enableReport())
        return fail("activation du rapport refusée");
    fresh_ = false;
    if (!waitFor(1500, [this] { return fresh_; }))
        return fail("aucune mesure reçue après activation");
    running_ = true;
    return true;
}

void Bno08x::end() {
    busClose();
    running_ = reset_done_ = needs_enable_ = fresh_ = report_seq_ok_ = false;
    errors_in_a_row_ = 0;
    std::fill(std::begin(seq_out_), std::end(seq_out_), uint8_t{0});
    last_measure_ = Clock::now();
}

bool Bno08x::poll() {
    for (int n = 0; n < 32; ++n) { // borné : on rend toujours la main
        Packet p;
        const Read r = receive(p);
        if (r == Read::Nothing)
            break;
        if (r == Read::Error) {
            // Une erreur isolée est normale (capteur occupé ou en redémarrage).
            if (errors_in_a_row_ >= 3 && Clock::now() - first_error_ > 500ms) {
                error_ = "bus I2C en erreur";
                return false;
            }
            return true;
        }
        handle(p);
    }
    // Le capteur a redémarré seul : il a perdu sa configuration.
    if (needs_enable_ && enableReport())
        needs_enable_ = false;
    return true;
}

bool Bno08x::take(Orientation &out) {
    if (!fresh_)
        return false;
    fresh_ = false;
    out = orientation_;
    return true;
}

double Bno08x::secondsSinceMeasure() const {
    return std::chrono::duration<double>(Clock::now() - last_measure_).count();
}

// ---- Paquets SHTP ---------------------------------------------------------------------

bool Bno08x::fail(const std::string &message) {
    error_ = message;
    end();
    return false;
}

bool Bno08x::send(uint8_t channel, const uint8_t *payload, size_t n) {
    uint8_t packet[MAX_SEND];
    if (n + 4 > sizeof packet)
        return false;
    packet[0] = static_cast<uint8_t>(n + 4);
    packet[1] = 0;
    packet[2] = channel;
    packet[3] = seq_out_[channel];
    std::memcpy(packet + 4, payload, n);
    for (int attempt = 0; attempt < 5; ++attempt) { // le capteur peut refuser s'il est occupé
        if (busWrite(packet, n + 4)) {
            ++seq_out_[channel];
            return true;
        }
        const int saved = errno;
        std::this_thread::sleep_for(10ms);
        errno = saved;
    }
    return false;
}

Bno08x::Read Bno08x::receive(Packet &p) {
    const auto error = [this] {
        ++stats_.bus_errors;
        if (errors_in_a_row_++ == 0)
            first_error_ = Clock::now();
        return Read::Error;
    };

    // 1) l'en-tête seul, pour connaître la longueur (bit 15 = continuation)
    uint8_t header[4];
    if (!busRead(header, sizeof header))
        return error();
    const size_t length = u16(header) & 0x7FFF;
    if (length == 0) {
        errors_in_a_row_ = 0;
        return Read::Nothing;
    }
    if (length < 4 || length > MAX_RECEIVE)
        return error();

    // 2) le paquet entier : le capteur répète l'en-tête
    buffer_.resize(length);
    if (!busRead(buffer_.data(), length))
        return error();
    const size_t actual = u16(buffer_.data()) & 0x7FFF;
    if (actual < 4 || actual > length)
        return error();

    errors_in_a_row_ = 0;
    p.channel = buffer_[2];
    p.payload.assign(buffer_.begin() + 4, buffer_.begin() + static_cast<std::ptrdiff_t>(actual));
    return Read::Packet;
}

bool Bno08x::enableReport() {
    uint8_t p[17] = {};
    p[0] = ID_SET_FEATURE;
    p[1] = report_;
    for (int i = 0; i < 4; ++i)
        p[5 + i] = static_cast<uint8_t>(interval_us_ >> (8 * i));
    return send(CH_CONTROL, p, sizeof p);
}

// Traite les paquets jusqu'à ce que done() soit vrai. Les erreurs de lecture sont tolérées :
// le capteur n'acquitte pas le bus pendant son redémarrage.
template <typename Done> bool Bno08x::waitFor(int timeout_ms, Done done) {
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!done()) {
        if (Clock::now() > deadline)
            return false;
        Packet p;
        if (receive(p) == Read::Packet)
            handle(p);
        else
            std::this_thread::sleep_for(3ms);
    }
    return true;
}

void Bno08x::handle(const Packet &p) {
    ++stats_.packets;
    if (p.channel == CH_INPUT) {
        parseReports(p.payload);
    } else if (p.channel == CH_EXEC && p.payload.size() == 1 &&
               p.payload[0] == EXEC_RESET_COMPLETE) {
        reset_done_ = true;
        report_seq_ok_ = false;
        if (running_) {
            ++stats_.resets;
            needs_enable_ = true;
        }
    }
}

// Un paquet du canal 3 contient un ou plusieurs rapports collés.
void Bno08x::parseReports(const std::vector<uint8_t> &data) {
    int64_t reference = 0; // unité : 100 µs
    for (size_t pos = 0; pos < data.size();) {
        const uint8_t *r = &data[pos];
        const size_t length = reportLength(r[0]);
        if (length == 0 || pos + length > data.size()) { // continuer décalerait tout
            ++stats_.unknown_reports;
            return;
        }
        if (r[0] == ID_BASE_TIMESTAMP)
            reference = -static_cast<int64_t>(s32(r + 1));
        else if (r[0] == ID_TIMESTAMP_REBASE)
            reference += s32(r + 1);
        else if (r[0] == report_)
            onQuaternion(r, reference);
        pos += length;
    }
}

void Bno08x::onQuaternion(const uint8_t *r, int64_t reference) {
    if (report_seq_ok_)
        stats_.lost_reports += static_cast<uint8_t>(r[1] - last_report_seq_ - 1);
    last_report_seq_ = r[1];
    report_seq_ok_ = true;

    const double x = s16(r + 4) / 16384.0, y = s16(r + 6) / 16384.0; // virgule fixe Q14
    const double z = s16(r + 8) / 16384.0, w = s16(r + 10) / 16384.0;
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (std::fabs(norm - 1.0) > 0.02) { // un quaternion d'orientation a une norme de 1
        ++stats_.bad_reports;
        return;
    }

    Orientation &o = orientation_;
    o.qx = x / norm;
    o.qy = y / norm;
    o.qz = z / norm;
    o.qw = w / norm;
    double roll, pitch, yaw;
    quaternionToEuler(o.qw, o.qx, o.qy, o.qz, roll, pitch, yaw);
    o.roll_deg = roll * 180.0 / M_PI;
    o.pitch_deg = pitch * 180.0 / M_PI;
    o.yaw_deg = yaw * 180.0 / M_PI;
    o.accuracy = r[2] & 0x03;
    const int64_t delay = ((r[2] & 0xFC) << 6) + r[3];
    o.offset_us = (reference + delay) * 100;
    if (o.offset_us > 0 || o.offset_us < -1000000) // incohérent : on garde l'heure de réception
        o.offset_us = 0;
    o.received = last_measure_ = Clock::now();
    fresh_ = true;
}

} // namespace robot::driver

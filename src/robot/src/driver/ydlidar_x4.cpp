/**
 * @file ydlidar_x4.cpp
 * @brief Driver série du lidar YDLIDAR X4.
 */
#include "robot/driver/ydlidar_x4.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <thread>

#include <asm/termbits.h> // à la place de <termios.h> : 128000 bauds demande termios2
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

namespace robot::driver {

namespace {

constexpr uint8_t CMD_FORCE_STOP = 0x00;     ///< Arrêt forcé.
constexpr uint8_t CMD_SCAN = 0x60;           ///< Début du scan.
constexpr uint8_t CMD_STOP = 0x65;           ///< Fin du scan.
constexpr size_t HEADER_SIZE = 10;           ///< Octets avant les mesures d'un paquet.
constexpr size_t MAX_SAMPLES = 80;           ///< Mesures par paquet, limite du SDK officiel
constexpr size_t MAX_POINTS_PER_SCAN = 1100; ///< 5000 points/s à 5 Hz, plus une marge
constexpr float MIN_RANGE_M = 0.12f;         ///< Portée minimale du X4.
constexpr float MAX_RANGE_M = 10.0f;         ///< Portée maximale du X4.

/**
 * @brief Lit un entier de 16 bits, octet de poids faible en premier.
 * @param p premier octet.
 * @return la valeur.
 */
uint16_t u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }

} // namespace

// ---- Décodage -------------------------------------------------------------------------

void X4Decoder::reset() {
    buffer_.clear();
    current_ = {};
    started_ = ready_ = false;
}

void X4Decoder::feed(const uint8_t *data, size_t n) {
    buffer_.insert(buffer_.end(), data, data + n);
    size_t pos = 0;
    while (buffer_.size() - pos >= HEADER_SIZE) {
        const uint8_t *p = &buffer_[pos];
        const size_t samples = p[3];
        // AA 55, nombre d'échantillons plausible, bit de contrôle des deux angles à 1
        if (p[0] != 0xAA || p[1] != 0x55 || samples == 0 || samples > MAX_SAMPLES || !(p[4] & 1) ||
            !(p[6] & 1)) {
            ++pos;
            continue;
        }
        const size_t size = HEADER_SIZE + 2 * samples;
        if (buffer_.size() - pos < size)
            break; // paquet coupé : la suite viendra à la prochaine lecture

        uint16_t check = 0; // XOR de tous les mots de 16 bits, sauf la somme elle-même
        for (size_t i = 0; i < size; i += 2)
            if (i != 8)
                check ^= u16(p + i);
        if (check != u16(p + 8)) {
            ++stats_.bad_checksums;
            ++pos; // un seul octet : ce AA 55 pouvait être une mesure
            continue;
        }
        onPacket(p);
        pos += size;
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
}

void X4Decoder::onPacket(const uint8_t *p) {
    ++stats_.packets;
    if (p[2] & 1) { // paquet « zéro » : un nouveau tour commence
        const auto now = Clock::now();
        if (started_) {
            current_.frequency_hz =
                (p[2] >> 1)
                    ? (p[2] >> 1) / 10.0f
                    : 1.0f /
                          std::max(1e-3f, std::chrono::duration<float>(now - scan_start_).count());
            finishScan();
        }
        current_ = {};
        scan_start_ = now;
        started_ = true;
    }
    if (!started_)
        return; // tour pris en route : incomplet

    const size_t samples = p[3];
    // Angles en 1/64 de degré, décalés d'un bit (le bit de contrôle)
    const double first = (u16(p + 4) >> 1) / 64.0, last = (u16(p + 6) >> 1) / 64.0;
    // Le paquet peut passer par 360 degrés : l'écart reste positif
    const double span = last < first ? last - first + 360.0 : last - first;
    const double step = samples > 1 ? span / static_cast<double>(samples - 1) : 0.0;
    for (size_t i = 0; i < samples; ++i) {
        const double mm = u16(p + HEADER_SIZE + 2 * i) / 4.0;
        if (mm < MIN_RANGE_M * 1000 || mm > MAX_RANGE_M * 1000)
            continue; // 0 = pas de mesure
        // Correction due au décalage entre le laser et l'axe de rotation
        const double fix = std::atan(21.8 * (155.3 - mm) / (155.3 * mm)) * 180.0 / M_PI;
        const double clockwise = first + step * static_cast<double>(i) + fix;
        // Le X4 compte dans le sens horaire, ROS dans le sens antihoraire
        float angle = static_cast<float>(std::fmod(720.0 - clockwise, 360.0));
        if (angle < 0 || angle >= 360.0f)
            angle = 0;
        current_.points.push_back({angle, static_cast<float>(mm / 1000.0)});
    }
}

void X4Decoder::finishScan() {
    if (current_.points.size() > MAX_POINTS_PER_SCAN)
        return; // un début de tour a été perdu : deux tours mélangés
    complete_ = std::move(current_);
    ready_ = true;
    ++stats_.scans;
}

bool X4Decoder::take(LidarScan &out) {
    if (!ready_)
        return false;
    ready_ = false;
    out = std::move(complete_);
    return true;
}

// ---- Port série -----------------------------------------------------------------------

YdlidarX4::~YdlidarX4() { end(); }

bool YdlidarX4::fail(const std::string &message) {
    error_ = message;
    end();
    return false;
}

bool YdlidarX4::configure(unsigned baudrate) {
    struct termios2 tio;
    if (::ioctl(fd_, TCGETS2, &tio) < 0)
        return false;
    tio.c_cflag &= ~(CBAUD | (CBAUD << IBSHIFT) | PARENB | CSTOPB | CSIZE | CRTSCTS);
    tio.c_cflag |= BOTHER | CS8 | CLOCAL | CREAD | HUPCL; // 8N1, vitesse libre
    tio.c_iflag = tio.c_oflag = tio.c_lflag = 0;          // octets bruts
    tio.c_cc[VMIN] = tio.c_cc[VTIME] = 0;
    tio.c_ispeed = tio.c_ospeed = baudrate;
    return ::ioctl(fd_, TCSETS2, &tio) >= 0;
}

bool YdlidarX4::command(uint8_t code) {
    const uint8_t bytes[2] = {0xA5, code};
    return ::write(fd_, bytes, sizeof bytes) == static_cast<ssize_t>(sizeof bytes);
}

// La carte USB du X4 commande le moteur par la ligne DTR (SupportMotorDtrCtrl dans le SDK).
void YdlidarX4::setMotor(bool on) {
    int flag = TIOCM_DTR;
    ::ioctl(fd_, on ? TIOCMBIS : TIOCMBIC, &flag); // sans effet si le port n'a pas de DTR
}

bool YdlidarX4::begin(const std::string &port, unsigned baudrate) {
    end();
    decoder_.reset();
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0)
        return fail("ouverture de " + port + " : " + std::strerror(errno));
    if (!configure(baudrate))
        return fail("réglage de " + port + " : " + std::strerror(errno));

    // Repartir d'un état connu : le lidar a pu rester en scan
    command(CMD_FORCE_STOP);
    std::this_thread::sleep_for(5ms);
    command(CMD_STOP);
    std::this_thread::sleep_for(30ms);
    ::ioctl(fd_, TCFLSH, TCIOFLUSH);

    setMotor(true);
    std::this_thread::sleep_for(500ms);
    if (!command(CMD_SCAN))
        return fail(std::string("envoi de la commande de scan : ") + std::strerror(errno));

    const uint32_t before = stats().packets;
    const auto deadline = Clock::now() + 4s;
    while (stats().packets == before) {
        if (Clock::now() > deadline)
            return fail("port ouvert mais aucun paquet valide (moteur, vitesse, alimentation ?)");
        if (!poll(50))
            return fail(error_);
    }
    return true;
}

void YdlidarX4::end() {
    if (fd_ < 0)
        return;
    command(CMD_FORCE_STOP);
    std::this_thread::sleep_for(5ms);
    command(CMD_STOP);
    std::this_thread::sleep_for(5ms);
    setMotor(false);
    ::close(fd_);
    fd_ = -1;
}

bool YdlidarX4::poll(int timeout_ms) {
    struct pollfd pfd = {fd_, POLLIN, 0};
    const int r = ::poll(&pfd, 1, timeout_ms);
    if (r == 0 || (r < 0 && errno == EINTR))
        return true;
    if (r < 0 || (pfd.revents & (POLLHUP | POLLERR | POLLNVAL))) {
        error_ = "lidar débranché";
        return false;
    }
    const uint32_t before = stats().packets;
    uint8_t chunk[1024];
    for (int n = 0; n < 16; ++n) {
        const ssize_t got = ::read(fd_, chunk, sizeof chunk);
        if (got < 0 && errno != EAGAIN && errno != EINTR) {
            error_ = std::string("lecture du lidar : ") + std::strerror(errno);
            return false;
        }
        if (got <= 0)
            break;
        decoder_.feed(chunk, static_cast<size_t>(got));
    }
    if (stats().packets != before)
        last_packet_ = Clock::now();
    return true;
}

double YdlidarX4::secondsSincePacket() const {
    return std::chrono::duration<double>(Clock::now() - last_packet_).count();
}

} // namespace robot::driver

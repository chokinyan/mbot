/**
 * @file mega_link.cpp
 * @brief Liaison série avec l'Arduino Mega.
 */
#include "robot/driver/mega_link.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

using namespace std::chrono_literals;

namespace robot::driver {

namespace {

constexpr auto SEND_PERIOD = 50ms;       ///< Une commande toutes les 50 ms.
constexpr auto COMMAND_LIFETIME = 300ms; ///< Vie d'une consigne de vitesse, plus court que MEGA_TIMEOUT_MS
constexpr auto STATE_LIFETIME = 500ms;   ///< Au-delà, le Mega est considéré absent.
constexpr size_t OVERHEAD = 5; ///< Octets autour des données : AA 55 type longueur ... somme

/**
 * @brief Somme de contrôle d'une trame.
 * @param from_type premier octet compté : le type.
 * @param n nombre d'octets : type, longueur et données.
 * @return la somme modulo 256.
 */
uint8_t checksum(const uint8_t *from_type, size_t n) {
    uint8_t sum = 0;
    for (size_t i = 0; i < n; ++i)
        sum = static_cast<uint8_t>(sum + from_type[i]);
    return sum;
}

/**
 * @brief Arrondit et limite une valeur à 16 bits, pour éviter qu'elle change de signe.
 * @param value valeur, jamais NaN ici.
 * @return l'entier le plus proche.
 */
int16_t toInt16(double value) {
    return static_cast<int16_t>(std::lround(std::clamp(value, -32767.0, 32767.0)));
}

/**
 * @brief Constante système correspondant à une vitesse.
 * @param baudrate vitesse en bauds.
 * @return la constante, B0 si la vitesse n'est pas gérée.
 */
speed_t speedConstant(unsigned baudrate) {
    switch (baudrate) {
    case 9600:
        return B9600;
    case 38400:
        return B38400;
    case 57600:
        return B57600;
    case 115200:
        return B115200;
    default:
        return B0;
    }
}

} // namespace

// ---- Trames ---------------------------------------------------------------------------

std::vector<uint8_t> megaFrame(uint8_t type, const void *data, uint8_t size) {
    std::vector<uint8_t> frame = {MEGA_SYNC1, MEGA_SYNC2, type, size};
    const auto *bytes = static_cast<const uint8_t *>(data);
    frame.insert(frame.end(), bytes, bytes + size);
    frame.push_back(checksum(&frame[2], size + 2u));
    return frame;
}

void MegaDecoder::feed(const uint8_t *data, size_t n) {
    buffer_.insert(buffer_.end(), data, data + n);
    size_t pos = 0;
    while (buffer_.size() - pos >= 4) {
        const uint8_t *p = &buffer_[pos];
        if (p[0] != MEGA_SYNC1 || p[1] != MEGA_SYNC2 || p[2] != MEGA_STATE ||
            p[3] != sizeof(MegaState)) {
            ++pos; // pas un début de trame : essayer l'octet suivant
            continue;
        }
        const size_t size = p[3] + OVERHEAD;
        if (buffer_.size() - pos < size)
            break; // trame coupée : la suite viendra à la prochaine lecture
        if (checksum(p + 2, p[3] + 2u) != p[size - 1]) {
            ++bad_checksums_;
            ++pos;
            continue;
        }
        std::memcpy(&state_, p + 4, sizeof state_);
        ready_ = true;
        pos += size;
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
}

bool MegaDecoder::take(MegaState &out) {
    if (!ready_)
        return false;
    ready_ = false;
    out = state_;
    return true;
}

// ---- Liaison --------------------------------------------------------------------------

MegaLink::MegaLink(std::string port, unsigned baudrate, std::array<int, 4> servo_ids)
    : port_(std::move(port)), baudrate_(baudrate), servo_ids_(servo_ids),
      thread_([this]() { run(); }) {}

MegaLink::~MegaLink() {
    stop_ = true;
    thread_.join();
}

void MegaLink::setSpeed(int id, double speed_m_s) {
    if (id < 1 || id > 6 || !std::isfinite(speed_m_s))
        return; // la consigne précédente expire : arrêt
    const std::lock_guard lock(mutex_);
    speed_[static_cast<size_t>(id - 1)] = speed_m_s;
    speed_time_[static_cast<size_t>(id - 1)] = Clock::now();
}

void MegaLink::setAngle(int id, double angle_deg) {
    if (id < 1 || id > 6 || !std::isfinite(angle_deg))
        return;
    const std::lock_guard lock(mutex_);
    angle_deg_[static_cast<size_t>(id - 1)] = std::clamp(angle_deg, -30.0, 30.0);
}

bool MegaLink::state(MegaState &out) const {
    const std::lock_guard lock(mutex_);
    out = state_;
    return state_time_ != Clock::time_point{} && Clock::now() - state_time_ < STATE_LIFETIME;
}

std::string MegaLink::error() const {
    const std::lock_guard lock(mutex_);
    return error_;
}

void MegaLink::setError(const std::string &message) {
    const std::lock_guard lock(mutex_);
    error_ = message;
}

MegaCmd MegaLink::command() const {
    MegaCmd cmd{};
    const std::lock_guard lock(mutex_);
    // La vérification est ici, et pas dans les nodes : si l'exécuteur se bloque, ce thread
    // continue d'envoyer des trames et le délai de sécurité du Mega ne jouerait jamais.
    const auto now = Clock::now();
    const bool fresh = std::all_of(speed_time_.begin(), speed_time_.end(), [now](auto t) {
        return t != Clock::time_point{} && now - t < COMMAND_LIFETIME;
    });
    if (fresh) {
        cmd.flags = MEGA_CMD_ENABLE;
        for (size_t i = 0; i < speed_.size(); ++i)
            cmd.speed_mm_s[i] = toInt16(speed_[i] * 1000.0);
    }
    for (size_t i = 0; i < servo_ids_.size(); ++i)
        cmd.angle_cdeg[i] = toInt16(angle_deg_[static_cast<size_t>(servo_ids_[i] - 1)] * 100.0);
    return cmd;
}

void MegaLink::run() {
    while (!stop_) {
        if (!open()) {
            close();
            // 2 s avant de réessayer, par petits morceaux pour pouvoir s'arrêter vite
            for (int i = 0; i < 20 && !stop_; ++i)
                std::this_thread::sleep_for(100ms);
            continue;
        }
        setError("");
        auto next_send = Clock::now();
        while (!stop_) {
            const auto now = Clock::now();
            if (now >= next_send) {
                if (!send(command()))
                    break;
                next_send = now + SEND_PERIOD;
            }
            if (!receive(5))
                break;
        }
        if (stop_)
            send(MegaCmd{}); // vitesses nulles, moteurs non autorisés
        close();
    }
}

bool MegaLink::open() {
    const speed_t speed = speedConstant(baudrate_);
    if (speed == B0) {
        setError("vitesse non gérée : " + std::to_string(baudrate_));
        return false;
    }
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    struct termios tio;
    if (fd_ < 0 || ::tcgetattr(fd_, &tio) < 0) {
        setError("ouverture de " + port_ + " : " + std::strerror(errno));
        return false;
    }
    ::cfmakeraw(&tio); // octets bruts, 8 bits sans parité
    tio.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | CRTSCTS);
    tio.c_cflag |= CLOCAL | CREAD;
    ::cfsetspeed(&tio, speed);
    if (::tcsetattr(fd_, TCSANOW, &tio) < 0) {
        setError("réglage de " + port_ + " : " + std::strerror(errno));
        return false;
    }
    ::tcflush(fd_, TCIOFLUSH);
    return true;
}

void MegaLink::close() {
    if (fd_ < 0)
        return;
    ::tcdrain(fd_);
    ::close(fd_);
    fd_ = -1;
}

bool MegaLink::send(const MegaCmd &cmd) {
    const auto frame = megaFrame(MEGA_CMD, &cmd, sizeof cmd);
    const ssize_t n = ::write(fd_, frame.data(), frame.size());
    if (n < 0 && errno != EAGAIN && errno != EINTR) {
        setError(std::string("envoi au Mega : ") + std::strerror(errno));
        return false;
    }
    return true; // trame partielle : le Mega la rejettera, la suivante part dans 50 ms
}

bool MegaLink::receive(int timeout_ms) {
    struct pollfd pfd = {fd_, POLLIN, 0};
    const int r = ::poll(&pfd, 1, timeout_ms);
    if (r == 0 || (r < 0 && errno == EINTR))
        return true;
    uint8_t chunk[256];
    const ssize_t got = r < 0 ? -1 : ::read(fd_, chunk, sizeof chunk);
    if ((pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) ||
        (got < 0 && errno != EAGAIN && errno != EINTR)) {
        setError("port série du Mega perdu");
        return false;
    }
    if (got <= 0)
        return true;
    decoder_.feed(chunk, static_cast<size_t>(got));
    MegaState received;
    if (decoder_.take(received)) {
        const std::lock_guard lock(mutex_);
        state_ = received;
        state_time_ = Clock::now();
    }
    return true;
}

} // namespace robot::driver

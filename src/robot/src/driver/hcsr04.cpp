/**
 * @file hcsr04.cpp
 * @brief Driver de l'ultrason HC-SR04 par l'interface GPIO du noyau.
 */
#include "robot/driver/hcsr04.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>

#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

namespace robot::driver {

namespace {

constexpr auto TIMEOUT = 60ms; ///< Attente maximale : sans obstacle, Echo reste haut environ 38 ms

/**
 * @brief Réserve un GPIO auprès du noyau.
 * @param chip_fd contrôleur GPIO ouvert.
 * @param gpio numéro GPIO (BCM).
 * @param flags sens et fronts à surveiller (`GPIO_V2_LINE_FLAG_...`).
 * @return le descripteur du GPIO, ou -1 avec la raison dans `errno`.
 */
int requestLine(int chip_fd, unsigned gpio, uint64_t flags) {
    struct gpio_v2_line_request request;
    std::memset(&request, 0, sizeof request);
    request.offsets[0] = gpio;
    request.num_lines = 1;
    request.config.flags = flags;
    std::strncpy(request.consumer, "rover-ultrason", sizeof request.consumer - 1);
    return ::ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &request) < 0 ? -1 : request.fd;
}

} // namespace

HcSr04::~HcSr04() { end(); }

bool HcSr04::fail(const std::string &message) {
    error_ = message;
    end();
    return false;
}

void HcSr04::end() {
    for (int *fd : {&trig_fd_, &echo_fd_}) {
        if (*fd >= 0)
            ::close(*fd);
        *fd = -1;
    }
}

bool HcSr04::begin(const std::string &chip, unsigned trig, unsigned echo) {
    end();
    const int chip_fd = ::open(chip.c_str(), O_RDWR | O_CLOEXEC);
    if (chip_fd < 0)
        return fail("ouverture de " + chip + " : " + std::strerror(errno));
    trig_fd_ = requestLine(chip_fd, trig, GPIO_V2_LINE_FLAG_OUTPUT);
    int error = errno;
    if (trig_fd_ >= 0) {
        echo_fd_ = requestLine(chip_fd, echo,
                               GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING |
                                   GPIO_V2_LINE_FLAG_EDGE_FALLING);
        error = errno;
    }
    ::close(chip_fd);
    if (!isOpen())
        return fail("GPIO" + std::to_string(trig_fd_ < 0 ? trig : echo) + " : " +
                    std::strerror(error));
    // Lecture non bloquante : measure() vide les fronts en retard sans rester coincée
    ::fcntl(echo_fd_, F_SETFL, ::fcntl(echo_fd_, F_GETFL) | O_NONBLOCK);
    return true;
}

bool HcSr04::setTrigger(bool high) {
    struct gpio_v2_line_values values;
    values.mask = 1;
    values.bits = high ? 1 : 0;
    return ::ioctl(trig_fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &values) >= 0;
}

uint32_t HcSr04::toMillimetres(uint64_t echo_ns) {
    // Aller-retour à 343 m/s : 0,1715 mm par microseconde
    const uint64_t mm = echo_ns * 1715 / 10'000'000;
    return mm < 20 || mm > 4000 ? 0 : static_cast<uint32_t>(mm);
}

bool HcSr04::measure(uint32_t &distance_mm) {
    distance_mm = 0;
    if (!isOpen()) {
        error_ = "GPIO non ouvert";
        return false;
    }
    struct gpio_v2_line_event event;
    while (::read(echo_fd_, &event, sizeof event) == static_cast<ssize_t>(sizeof event)) {
    } // fronts en retard de la mesure précédente

    if (!setTrigger(true))
        return fail(std::string("Trig : ") + std::strerror(errno));
    const auto pulse_end = Clock::now() + 12us; // 10 µs au moins : trop court pour un sleep
    while (Clock::now() < pulse_end) {
    }
    if (!setTrigger(false))
        return fail(std::string("Trig : ") + std::strerror(errno));

    // Les fronts sont datés par le noyau : le retard de ce thread ne fausse pas la mesure
    uint64_t rising_ns = 0;
    const auto deadline = Clock::now() + TIMEOUT;
    while (true) {
        const auto left =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
        struct pollfd pfd = {echo_fd_, POLLIN, 0};
        if (left <= 0ms || ::poll(&pfd, 1, static_cast<int>(left.count())) == 0) {
            if (rising_ns != 0)
                return true; // Echo encore haut : rien à portée
            error_ = "aucune réponse sur Echo";
            return false;
        }
        const ssize_t n = ::read(echo_fd_, &event, sizeof event);
        if (n < 0 && errno != EAGAIN && errno != EINTR)
            return fail(std::string("Echo : ") + std::strerror(errno));
        if (n != static_cast<ssize_t>(sizeof event))
            continue;
        if (event.id == GPIO_V2_LINE_EVENT_RISING_EDGE) {
            rising_ns = event.timestamp_ns;
        } else if (rising_ns != 0) {
            distance_mm = toMillimetres(event.timestamp_ns - rising_ns);
            return true;
        }
    }
}

} // namespace robot::driver

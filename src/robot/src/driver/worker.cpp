/**
 * @file worker.cpp
 * @brief Thread d'un appareil : connexion, lecture, reconnexion.
 */
#include "robot/driver/worker.hpp"

#include <algorithm>
#include <exception>
#include <utility>

using namespace std::chrono_literals;

namespace robot::driver {

Worker::~Worker() { stop(); }

void Worker::start(Device device, std::chrono::milliseconds retry) {
    thread_ = std::thread([this, device = std::move(device), retry]() { run(device, retry); });
}

void Worker::stop() {
    {
        const std::lock_guard lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable())
        thread_.join();
}

bool Worker::stopping() const {
    const std::lock_guard lock(mutex_);
    return stop_;
}

bool Worker::sleep(std::chrono::milliseconds duration) {
    std::unique_lock lock(mutex_);
    return !wake_.wait_for(lock, duration, [this] { return stop_; });
}

void Worker::run(const Device &device, std::chrono::milliseconds retry) {
    // Appelle une fonction de l'appareil. Une exception devient un échec, à ne pas répéter en
    // boucle.
    bool threw = false;
    const auto guarded = [&device, &threw](const auto &call) {
        try {
            return call();
        } catch (const std::exception &e) {
            threw = true;
            if (device.crashed)
                device.crashed(e.what());
        }
        return false;
    };

    while (!stopping()) {
        bool failed = !guarded(device.open);
        if (!failed)
            while (!stopping() && guarded(device.step)) {
            }
        if (device.close)
            guarded([&device] {
                device.close();
                return true;
            });

        // Appareil perdu : on rouvre tout de suite. Appareil absent ou exception : on patiente.
        failed = failed || threw;
        threw = false;
        for (auto waited = 0ms; failed && waited < retry; waited += 100ms) {
            if (device.idle)
                guarded([&device] {
                    device.idle();
                    return true;
                });
            if (!sleep(std::min<std::chrono::milliseconds>(100ms, retry - waited)))
                break;
        }
    }
}

} // namespace robot::driver

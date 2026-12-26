#pragma once

#include "robot/driver/bno08x.hpp"
#include "sim_bno08x.hpp"

#include <chrono>
#include <mutex>
#include <string>
#include <thread>

// Le vrai driver, branché sur le capteur simulé.
struct SimulatedImu : robot::driver::Bno08x {
    using Orientation = robot::driver::Orientation;

    SimBno08x sim;
    std::mutex mutex; // à prendre pour toucher à sim pendant qu'un autre thread utilise le driver

    bool busOpen(const std::string &, int) override { return true; }
    void busClose() override {}
    bool busRead(uint8_t *d, size_t n) override {
        const std::lock_guard lock(mutex);
        return sim.read(d, n);
    }
    bool busWrite(const uint8_t *d, size_t n) override {
        const std::lock_guard lock(mutex);
        return sim.write(d, n);
    }

    // Fait tourner poll() comme le node ; compte les mesures. Faux si poll() abandonne.
    bool runFor(std::chrono::milliseconds t, int &count, Orientation &o) {
        const auto end = std::chrono::steady_clock::now() + t;
        while (std::chrono::steady_clock::now() < end) {
            if (!poll())
                return false;
            if (take(o))
                ++count;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return true;
    }
};

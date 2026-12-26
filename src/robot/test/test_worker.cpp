#include "robot/driver/worker.hpp"

#include <atomic>
#include <stdexcept>

#include <gtest/gtest.h>

using namespace std::chrono_literals;
using robot::driver::Device;
using robot::driver::Worker;

TEST(Worker, RouvreToutDeSuiteUnAppareilPerdu) {
    std::atomic<int> opened{0}, closed{0}, steps{0};
    Worker worker;
    Device device;
    device.open = [&] { return ++opened > 0; };
    device.step = [&] {
        worker.sleep(1ms);
        return ++steps % 5 != 0; // perdu tous les 5 tours
    };
    device.close = [&] { ++closed; };
    worker.start(device, 10s); // attente jamais utilisée ici
    std::this_thread::sleep_for(200ms);
    worker.stop();
    EXPECT_GT(opened, 3);
    EXPECT_EQ(opened, closed);
}

TEST(Worker, PatienteSiAbsentEtSArreteVite) {
    std::atomic<int> opened{0}, idle{0};
    Worker worker;
    Device device;
    device.open = [&] {
        ++opened;
        return false;
    };
    device.step = [] { return true; };
    device.idle = [&] { ++idle; };
    worker.start(device, 10s);
    std::this_thread::sleep_for(350ms);
    EXPECT_EQ(opened, 1);
    EXPECT_GE(idle, 3);
    const auto start = std::chrono::steady_clock::now();
    worker.stop();
    EXPECT_LT(std::chrono::steady_clock::now() - start, 80ms);
}

TEST(Worker, UneExceptionEstUnePanneCommeUneAutre) {
    std::atomic<int> opened{0}, crashed{0};
    Worker worker;
    Device device;
    device.open = [&] { return ++opened > 0; };
    device.step = []() -> bool { throw std::runtime_error("aïe"); };
    device.close = [] { throw std::runtime_error("encore"); };
    device.crashed = [&](const std::string &) { ++crashed; };
    worker.start(device, 100ms);
    std::this_thread::sleep_for(350ms);
    worker.stop();
    EXPECT_GE(opened, 3); // toujours en vie
    EXPECT_LE(opened, 5); // sans tourner en boucle
    EXPECT_EQ(crashed, 2 * opened);
}

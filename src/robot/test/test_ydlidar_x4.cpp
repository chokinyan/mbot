#include "robot/driver/ydlidar_x4.hpp"

#include <atomic>
#include <cmath>
#include <gtest/gtest.h>
#include <pty.h>
#include <thread>
#include <unistd.h>

using namespace std::chrono_literals;
using namespace robot::driver;
using Bytes = std::vector<uint8_t>;

namespace {

uint16_t angle(double deg) { return static_cast<uint16_t>((std::lround(deg * 64) << 1) | 1); }

Bytes packet(uint8_t ct, double first, double last, const std::vector<double> &mm) {
    std::vector<uint16_t> w = {0x55AA, static_cast<uint16_t>(mm.size() << 8 | ct), angle(first),
                               angle(last), 0};
    for (const double d : mm)
        w.push_back(static_cast<uint16_t>(std::lround(d * 4)));
    uint16_t cs = 0;
    for (const uint16_t v : w)
        cs ^= v;
    w[4] = cs;
    Bytes out;
    for (const uint16_t v : w) {
        out.push_back(static_cast<uint8_t>(v));
        out.push_back(static_cast<uint8_t>(v >> 8));
    }
    return out;
}

void append(Bytes &a, const Bytes &b) { a.insert(a.end(), b.begin(), b.end()); }

// Un tour à 7 Hz : 18 paquets de 40 points, obstacle à `mm` partout.
Bytes turn(double mm) {
    Bytes out = packet(70 << 1 | 1, 0, 0, {0});
    for (int i = 0; i < 18; ++i)
        append(out, packet(0, i * 20, i * 20 + 19.5, std::vector<double>(40, mm)));
    return out;
}

} // namespace

TEST(X4Decoder, ExempleDeLaDocOfficielle) {
    const Bytes zero = {0xAA, 0x55, 0x01, 0x01, 0x53, 0xAE, 0x53, 0xAE, 0xAB, 0x54, 0x00, 0x00};
    X4Decoder d;
    d.feed(zero.data(), zero.size());
    EXPECT_EQ(d.stats().packets, 1u);
    EXPECT_EQ(d.stats().bad_checksums, 0u);
}

TEST(X4Decoder, AnglesCorrigesEtSensRos) {
    // Doc officielle : corrections de -6,7622° à 1000 mm et -7,8374° à 8000 mm
    Bytes s = packet(1, 0, 0, {0});
    append(s, packet(0, 90, 100, {1000, 0, 8000}));
    append(s, packet(0, 355, 5, {1000, 1000, 1000})); // passage par 360°
    append(s, packet(1, 0, 0, {0}));
    X4Decoder d;
    d.feed(s.data(), s.size());
    LidarScan scan;
    ASSERT_TRUE(d.take(scan));
    ASSERT_EQ(scan.points.size(), 5u); // le 0 est écarté
    EXPECT_NEAR(scan.points[0].angle_deg, 360 - (90 - 6.7622), 0.01);
    EXPECT_NEAR(scan.points[1].angle_deg, 360 - (100 - 7.8374), 0.01);
    EXPECT_NEAR(scan.points[1].distance_m, 8.0, 1e-4);
    EXPECT_NEAR(scan.points[3].angle_deg, 6.7622, 0.01);
    EXPECT_FALSE(d.take(scan));
}

TEST(X4Decoder, FluxCoupeOctetParOctetEtCorrompu) {
    Bytes s = {0x12, 0xAA, 0x55, 0x00}; // bruit de démarrage
    append(s, turn(2000));
    Bytes damaged = turn(2000);
    damaged[12 + 90 + 20] ^= 0xFF; // un octet abîmé dans le 2e paquet de points
    append(s, damaged);
    append(s, turn(2000));
    X4Decoder d;
    std::vector<size_t> sizes;
    for (const uint8_t b : s) {
        d.feed(&b, 1);
        LidarScan scan;
        if (d.take(scan)) {
            sizes.push_back(scan.points.size());
            EXPECT_FLOAT_EQ(scan.frequency_hz, 7.0f);
        }
    }
    EXPECT_EQ(sizes, (std::vector<size_t>{720, 680})); // seul le paquet abîmé est perdu
    EXPECT_GE(d.stats().bad_checksums, 1u);
}

TEST(X4Decoder, BruitAleatoire) {
    X4Decoder d;
    uint32_t x = 1;
    for (int i = 0; i < 300000; ++i) {
        x = x * 1664525 + 1013904223;
        const uint8_t b = (i % 5 == 0) ? 0xAA : (i % 5 == 1) ? 0x55 : static_cast<uint8_t>(x >> 24);
        d.feed(&b, 1);
    }
    SUCCEED();
}

// Le vrai code série (128000 bauds compris) contre un port virtuel.
TEST(YdlidarX4, PortSerieComplet) {
    int master, slave;
    char name[64];
    ASSERT_EQ(openpty(&master, &slave, name, nullptr, nullptr), 0);
    std::atomic<bool> stop{false}, scanning{false}, stopped{false};
    std::thread device([&] {
        Bytes in;
        size_t pos = 0;
        const Bytes data = turn(1500);
        while (!stop) {
            fd_set set;
            FD_ZERO(&set);
            FD_SET(master, &set);
            timeval tv = {0, 2000};
            uint8_t b[64];
            if (select(master + 1, &set, nullptr, nullptr, &tv) > 0) {
                const ssize_t n = read(master, b, sizeof b);
                for (ssize_t i = 0; i + 1 < n; i += 2) {
                    if (b[i] == 0xA5 && b[i + 1] == 0x60) {
                        scanning = true;
                        const uint8_t head[] = {0xA5, 0x5A, 0x05, 0, 0, 0x40, 0x81};
                        EXPECT_EQ(write(master, head, 7), 7);
                    }
                    if (b[i] == 0xA5 && b[i + 1] == 0x65) {
                        stopped = scanning.load();
                        scanning = false;
                    }
                }
            }
            if (scanning) {
                const size_t n = std::min<size_t>(97, data.size() - pos);
                EXPECT_EQ(write(master, &data[pos], n), static_cast<ssize_t>(n));
                pos = (pos + n) % data.size();
            }
        }
    });

    YdlidarX4 lidar;
    const bool ok = lidar.begin(name);
    EXPECT_TRUE(ok) << lidar.error();
    int scans = 0;
    LidarScan scan;
    const auto end = std::chrono::steady_clock::now() + 1s;
    while (ok && std::chrono::steady_clock::now() < end) {
        EXPECT_TRUE(lidar.poll(50));
        if (lidar.take(scan)) {
            ++scans;
            EXPECT_EQ(scan.points.size(), 720u);
        }
    }
    EXPECT_GT(scans, 3);
    EXPECT_EQ(lidar.stats().bad_checksums, 0u);
    lidar.end();
    std::this_thread::sleep_for(50ms);
    EXPECT_TRUE(stopped); // le scan est arrêté proprement
    stop = true;
    device.join();

    // Débranchement
    std::thread again([&] {
        const Bytes data = turn(1500);
        std::this_thread::sleep_for(700ms);
        EXPECT_GT(write(master, data.data(), 500), 0);
        std::this_thread::sleep_for(100ms);
        close(master);
    });
    EXPECT_TRUE(lidar.begin(name)) << lidar.error();
    again.join();
    bool alive = true;
    for (int i = 0; i < 20 && alive; ++i)
        alive = lidar.poll(20);
    EXPECT_FALSE(alive);
    close(slave);
}

TEST(YdlidarX4, PortInexistant) {
    YdlidarX4 lidar;
    EXPECT_FALSE(lidar.begin("/dev/ttyInexistant"));
    EXPECT_NE(lidar.error().find("No such file"), std::string::npos);
}

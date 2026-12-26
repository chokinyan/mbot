#include "robot/driver/usb_ports.hpp"
#include "robot/obstacle.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>

using namespace robot;
namespace fs = std::filesystem;

TEST(DistanceLibre, ToutDroit) {
    EXPECT_NEAR(freeDistance({{1.0, 0.0}}, {0.3, 0}, 3), 0.70, 0.021); // depuis le bout du rover
    EXPECT_NEAR(freeDistance({{-1.0, 0.2}}, {-0.3, 0}, 3), 0.70, 0.021);
    EXPECT_TRUE(std::isinf(freeDistance({{1.0, 0.0}}, {-0.3, 0}, 3))); // derrière lui
    EXPECT_TRUE(std::isinf(freeDistance({{1.0, 0.4}}, {0.3, 0}, 3)));  // à côté
    EXPECT_TRUE(std::isinf(freeDistance({{1.0, 0.0}}, {0, 0}, 3)));
    EXPECT_TRUE(std::isinf(freeDistance({{0.1, 0.1}}, {0.3, 0}, 3))); // une pièce du rover
}

TEST(DistanceLibre, EnVirage) {
    const motor::Drive left{0.3, 0.3}, right{0.3, -0.3}; // rayon 1 m
    const std::vector<Point> on_left{{0.9, 0.6}};
    EXPECT_LT(freeDistance(on_left, left, 3), 1.0);
    EXPECT_TRUE(std::isinf(freeDistance(on_left, {0.3, 0}, 3)));
    EXPECT_TRUE(std::isinf(freeDistance(on_left, right, 1.5)));
}

TEST(DistanceLibre, MurLonge) {
    std::vector<Point> wall; // à 5 cm des roues : on peut le longer, pas tourner vers lui
    for (double x = -2; x < 2; x += 0.05)
        wall.push_back({x, 0.30});
    EXPECT_TRUE(std::isinf(freeDistance(wall, {0.3, 0}, 1.5)));
    EXPECT_LT(freeDistance(wall, {0.3, 0.3}, 1.5), 0.3);
}

TEST(Protection, RalentitSArreteEtRepart) {
    ObstacleGuard guard(0.25);
    const motor::Drive order{0.3, 0.1};
    const auto at = [&](double free) { return guard.apply({{HALF_LENGTH_M + free, 0}}, {0.3, 0}); };
    EXPECT_DOUBLE_EQ(guard.apply({}, order).v, 0.3);
    EXPECT_DOUBLE_EQ(at(0.8).v, 0.3);
    EXPECT_NEAR(at(0.40).v, 0.15, 0.025);
    EXPECT_DOUBLE_EQ(at(0.20).v, 0);
    EXPECT_TRUE(guard.blocked());
    EXPECT_DOUBLE_EQ(at(0.32).v, 0); // repart un peu plus loin, pour ne pas hésiter
    EXPECT_GT(at(0.45).v, 0);
    EXPECT_LT(guard.apply({{HALF_LENGTH_M + 0.1, 0}}, {-0.3, 0}).v, 0); // reculer reste possible
}

TEST(Protection, ApprocheSansJamaisToucher) {
    for (const double speed : {0.1, 0.3, 1.0}) {
        ObstacleGuard guard(0.25);
        double distance = 2.5; // devant les roues ; mesure en retard de 0,3 s
        std::vector<double> history(6, distance);
        for (int i = 0; i < 1000; ++i) {
            const auto out = guard.apply({{HALF_LENGTH_M + history.front(), 0}}, {speed, 0});
            distance -= out.v * 0.05;
            history.erase(history.begin());
            history.push_back(distance);
        }
        EXPECT_TRUE(guard.blocked()) << speed;
        EXPECT_GT(distance, 0.15) << speed;
        EXPECT_LT(distance, 0.35) << speed;
    }
}

TEST(Ultrason, OccupeSonCone) {
    std::vector<Point> points;
    addSonar(points, {0.164, 0.045}, false, 0);
    EXPECT_TRUE(points.empty());
    addSonar(points, {0.164, 0.045}, false, 0.5);
    EXPECT_NEAR(freeDistance(points, {0.3, 0}, 3), 0.5 + 0.164 - HALF_LENGTH_M, 0.04);
    points.clear();
    addSonar(points, {-0.164, 0}, true, 0.5);
    EXPECT_NEAR(freeDistance(points, {-0.3, 0}, 3), 0.5 + 0.164 - HALF_LENGTH_M, 0.04);
}

TEST(PortDuLidar, TrouveParSaPuce) {
    std::string root = (fs::temp_directory_path() / "ports_XXXXXX").string();
    ASSERT_NE(::mkdtemp(root.data()), nullptr);
    const auto plug = [&](const std::string &name, const std::string &vendor,
                          const std::string &product) {
        const fs::path usb = fs::path(root) / "usb" / name, port = usb / "1-1:1.0" / name;
        fs::create_directories(port);
        std::ofstream(usb / "idVendor") << vendor << "\n";
        std::ofstream(usb / "idProduct") << product << "\n";
        fs::create_directories(fs::path(root) / "tty" / name);
        fs::create_directory_symlink(port, fs::path(root) / "tty" / name / "device");
    };
    EXPECT_TRUE(driver::lidarPorts(root + "/tty").empty()); // rien de branché
    plug("ttyACM0", "2341", "0042");                        // Arduino Mega
    plug("ttyUSB0", "1a86", "7523");                        // copie d'Arduino
    plug("ttyUSB1", "0403", "6001");                        // autre adaptateur
    plug("ttyUSB2", "10c4", "ea60");                        // YDLIDAR X4
    fs::create_directories(root + "/tty/ttyAMA0");          // liaison avec le Mega
    EXPECT_EQ(driver::lidarPorts(root + "/tty"),
              (std::vector<std::string>{"/dev/ttyUSB2", "/dev/ttyUSB1"}));
    fs::remove_all(root);
}

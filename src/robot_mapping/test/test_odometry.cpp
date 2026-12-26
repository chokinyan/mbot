#include "robot_mapping/odometry.hpp"

#include <gtest/gtest.h>

using robot_mapping::Odometry;

TEST(Odometry, LigneDroiteDansLeCapDeLImu) {
    Odometry odom;
    odom.imuYaw(1.0); // cap de départ quelconque : il devient le zéro
    odom.imuYaw(1.0 + M_PI_2);
    for (int i = 0; i < 100; ++i)
        odom.wheels(0.2, 0.2, 0.05);
    EXPECT_NEAR(odom.x(), 0.0, 1e-9);
    EXPECT_NEAR(odom.y(), 1.0, 1e-9);
}

TEST(Odometry, CercleSansImu) {
    Odometry odom; // rayon 1 m : un tour complet ramène au départ
    const double omega = 0.2, dt = 0.01, half = Odometry::TRACK_M / 2;
    const int steps = static_cast<int>(std::lround(2 * M_PI / omega / dt));
    for (int i = 0; i < steps / 2; ++i)
        odom.wheels(omega * (1 - half), omega * (1 + half), dt);
    EXPECT_NEAR(odom.y(), 2.0, 0.01);
    for (int i = 0; i < steps - steps / 2; ++i)
        odom.wheels(omega * (1 - half), omega * (1 + half), dt);
    EXPECT_NEAR(std::hypot(odom.x(), odom.y()), 0.0, 0.01);
}

TEST(Odometry, PassageParPiEtCoupureImu) {
    Odometry odom;
    odom.imuYaw(3.1);
    odom.imuYaw(-3.1); // + 0,083 rad, pas - 6,2
    EXPECT_NEAR(odom.yaw(), 2 * M_PI - 6.2, 1e-9);
    odom.imuLost();
    odom.imuYaw(0.5); // l'IMU a redémarré avec un autre zéro : pas de saut
    EXPECT_NEAR(odom.yaw(), 2 * M_PI - 6.2, 1e-9);
}

TEST(Odometry, LImuRedemarrePendantLaCarte) {
    Odometry odom;
    odom.imuYaw(1.0, 1);
    odom.imuYaw(1.5, 1);
    odom.imuYaw(0.0, 2); // cap reparti de zéro : le rover n'a pas tourné
    EXPECT_NEAR(odom.yaw(), 0.5, 1e-9);
    odom.imuYaw(0.1, 2);
    EXPECT_NEAR(odom.yaw(), 0.6, 1e-9);
}

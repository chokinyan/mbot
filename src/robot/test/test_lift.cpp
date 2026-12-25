#include "robot/lift.hpp"

#include <gtest/gtest.h>

using namespace std::chrono_literals;

// Avance le temps par pas de 50 ms, comme main.
struct Essai {
    robot::LiftDetector lift{45.0};
    robot::LiftDetector::Time now{std::chrono::hours(1)};

    void step(std::chrono::milliseconds duration, bool moving, double tilt, bool stopped) {
        for (auto t = 0ms; t < duration; t += 50ms) {
            now += 50ms;
            lift.update(now, moving, tilt, stopped);
        }
    }
};

TEST(Lift, RoulerOuFreinerNEstPasPorter) {
    Essai r;
    r.step(10s, true, 15, false); // roule, secoué et penché dans une pente
    EXPECT_FALSE(r.lift.lifted());
    r.step(1500ms, true, 5, true); // s'arrête et se balance encore
    r.step(3s, false, 0, true);
    EXPECT_FALSE(r.lift.lifted());
}

TEST(Lift, PorteMoteursArretes) {
    Essai r;
    r.step(3s, false, 0, true);
    r.step(300ms, true, 0, true); // simple choc
    EXPECT_FALSE(r.lift.lifted());
    r.step(500ms, false, 0, true);
    r.step(1s, true, 3, true);
    EXPECT_TRUE(r.lift.lifted());
    EXPECT_FALSE(r.lift.tipped());
    r.step(1500ms, false, 0, true); // tenu immobile un instant
    EXPECT_TRUE(r.lift.lifted());
    r.step(200ms, true, 0, true);
    r.step(1900ms, false, 0, true);
    EXPECT_TRUE(r.lift.lifted());
    r.step(300ms, false, 0, true); // reposé depuis 2 s
    EXPECT_FALSE(r.lift.lifted());
}

TEST(Lift, RenverseEnRoulant) {
    Essai r;
    r.step(2s, true, 10, false);
    r.step(200ms, true, 60, false); // trop bref
    EXPECT_FALSE(r.lift.tipped());
    r.step(50ms, true, 10, false);
    r.step(500ms, true, 60, false);
    EXPECT_TRUE(r.lift.tipped());
    EXPECT_TRUE(r.lift.lifted());
    r.step(10s, false, 90, true); // couché sur le côté : reste bloqué
    EXPECT_TRUE(r.lift.lifted());
    r.step(500ms, false, 42, true); // sous le seuil, mais encore dans la marge
    EXPECT_TRUE(r.lift.tipped());
    r.step(2500ms, false, 5, true);
    EXPECT_FALSE(r.lift.tipped());
    EXPECT_FALSE(r.lift.lifted());
}

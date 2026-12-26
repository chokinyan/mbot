#include "simulated_imu.hpp"

#include <cmath>
#include <functional>
#include <gtest/gtest.h>
#include <thread>

using namespace std::chrono_literals;
using robot::driver::Bno08x;
using robot::driver::Orientation;

TEST(Euler, ConventionRos) {
    const auto check = [](double r, double p, double y) {
        const double d = M_PI / 360; // demi-angle, en radians
        const double cr = cos(r * d), sr = sin(r * d), cp = cos(p * d), sp = sin(p * d);
        const double cy = cos(y * d), sy = sin(y * d);
        double roll, pitch, yaw;
        robot::driver::quaternionToEuler(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                                         cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
                                         roll, pitch, yaw);
        EXPECT_NEAR(roll * 180 / M_PI, r, 1e-6);
        EXPECT_NEAR(pitch * 180 / M_PI, p, 1e-6);
        EXPECT_NEAR(yaw * 180 / M_PI, y, 1e-6);
    };
    check(30, 0, 0);
    check(0, 10, 0);
    check(0, 0, 45);
    check(30, 10, 45);
    check(-60, -80, -170);
}

TEST(Bno08x, DemarreMalgreLeSilencePendantLeReset) {
    SimulatedImu imu;
    imu.sim.boot_ms = 300;
    ASSERT_TRUE(imu.begin("", 0x4A)) << imu.error();
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(500ms, count, o));
    EXPECT_NEAR(count, 25, 4); // 50 Hz
    EXPECT_NEAR(o.roll_deg, 30, 0.05);
    EXPECT_NEAR(o.pitch_deg, 10, 0.05);
    EXPECT_NEAR(o.yaw_deg, 45, 0.05);
    EXPECT_EQ(o.accuracy, 3);
    EXPECT_EQ(o.offset_us, -10000); // -12 ms + 2 ms
    EXPECT_EQ(imu.stats().lost_reports, 0u);
}

TEST(Bno08x, RapportSansMagnetometre) {
    SimulatedImu imu;
    ASSERT_TRUE(imu.begin("", 0x4A, Bno08x::GAME_ROTATION_VECTOR)) << imu.error();
    EXPECT_EQ(imu.sim.report, 0x08);
}

TEST(Bno08x, SeReconfigureApresUnResetInattendu) {
    SimulatedImu imu;
    ASSERT_TRUE(imu.begin("", 0x4A));
    imu.sim.reset();
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(500ms, count, o));
    EXPECT_EQ(imu.stats().resets, 1u);
    EXPECT_EQ(imu.sim.features, 2);
    EXPECT_GT(count, 10);
}

TEST(Bno08x, ChangeDeReferenceQuandLeCapSaute) {
    SimulatedImu imu;
    ASSERT_TRUE(imu.begin("", 0x4A, Bno08x::GAME_ROTATION_VECTOR));
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(100ms, count, o));
    const uint8_t first = o.yaw_reference;
    ASSERT_TRUE(imu.runFor(100ms, count, o));
    EXPECT_EQ(o.yaw_reference, first); // rien de spécial : pas de changement
    imu.sim.reset();
    ASSERT_TRUE(imu.runFor(400ms, count, o));
    const uint8_t after_reset = o.yaw_reference;
    EXPECT_NE(after_reset, first);
    ASSERT_TRUE(imu.zeroYaw());
    EXPECT_FALSE(imu.take(o)); // les mesures d'avant sont jetées
    ASSERT_TRUE(imu.runFor(100ms, count, o));
    EXPECT_NE(o.yaw_reference, after_reset);
}

TEST(Bno08x, RefuseUnQuaternionFaux) {
    SimulatedImu imu;
    ASSERT_TRUE(imu.begin("", 0x4A));
    Orientation o;
    imu.take(o);
    imu.sim.quat[3] = 0;
    int count = 0;
    ASSERT_TRUE(imu.runFor(200ms, count, o));
    EXPECT_LE(count, 1); // une mesure correcte pouvait déjà attendre
    EXPECT_GT(imu.stats().bad_reports, 5u);
}

TEST(Bno08x, CapteurAbsentPuisDebranche) {
    SimulatedImu imu;
    imu.sim.present = false;
    EXPECT_FALSE(imu.begin("", 0x4A));
    imu.sim.present = true;
    ASSERT_TRUE(imu.begin("", 0x4A));
    imu.sim.present = false;
    int count = 0;
    Orientation o;
    EXPECT_FALSE(imu.runFor(1500ms, count, o));
}

TEST(Bno08x, CapteurMuet) {
    SimulatedImu imu;
    ASSERT_TRUE(imu.begin("", 0x4A));
    imu.sim.mute = true;
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(300ms, count, o));
    EXPECT_GT(imu.secondsSinceMeasure(), 0.2);
}

static std::vector<robot::driver::ImuFeature> features(std::vector<std::string> names) {
    std::vector<robot::driver::ImuFeature> out;
    for (const auto &name : names) {
        out.emplace_back();
        EXPECT_TRUE(robot::driver::imuFeature(name, out.back())) << name;
    }
    return out;
}

static const std::vector<std::string> ALL = {
    "gyro",  "acceleration", "stability", "stability_change",   "tap",   "shake",
    "flip",  "pickup",       "tilt",      "significant_motion", "steps", "activity",
    "sleep", "pocket",       "circle"};

TEST(Fonctions, ToutesActiveesEtConfirmees) {
    SimulatedImu imu;
    imu.sim.unsupported = {Bno08x::FLIP};
    imu.setFeatures(features(ALL));
    ASSERT_TRUE(imu.begin("", 0x4A)) << imu.error();
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(600ms, count, o));
    EXPECT_NEAR(count, 30, 5);                     // l'orientation garde son rythme
    EXPECT_EQ(imu.sim.enabled.size(), ALL.size()); // orientation comprise, sans « flip »
    for (const auto &f : imu.features())
        EXPECT_EQ(imu.confirmed(f.id), f.id != Bno08x::FLIP) << robot::driver::imuFeatureName(f.id);
}

TEST(Fonctions, DecodeMouvementEtEtats) {
    SimulatedImu imu;
    imu.setFeatures(features(ALL));
    imu.sim.gyro[2] = -512; // -1 rad/s
    imu.sim.accel[0] = 384; // 1,5 m/s²
    ASSERT_TRUE(imu.begin("", 0x4A));
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(300ms, count, o));
    imu.sim.detect(Bno08x::STABILITY_CLASSIFIER, {4, 0});
    imu.sim.detect(Bno08x::STEP_COUNTER, {0, 0, 0, 0, 0x2C, 1, 0, 0}, 4);
    imu.sim.detect(Bno08x::ACTIVITY, {0x80, 4, 0, 0, 0, 0, 90, 0, 0, 0, 0, 0});
    ASSERT_TRUE(imu.runFor(100ms, count, o));
    EXPECT_DOUBLE_EQ(imu.motion().gyro[2], -1.0);
    EXPECT_DOUBLE_EQ(imu.motion().accel[0], 1.5);
    EXPECT_EQ(imu.motion().stability, 4);
    EXPECT_EQ(imu.motion().steps, 300);
    EXPECT_EQ(imu.motion().activity, 4);
    EXPECT_EQ(imu.stats().unknown_reports, 0u);
    EXPECT_EQ(imu.stats().lost_reports, 0u);
}

TEST(Fonctions, EvenementsDansLOrdre) {
    SimulatedImu imu;
    imu.setFeatures(features(ALL));
    ASSERT_TRUE(imu.begin("", 0x4A));
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(300ms, count, o));
    imu.sim.detect(Bno08x::TAP, {0x70});
    imu.sim.detect(Bno08x::SHAKE, {5, 0}, 4); // canal « réveil »
    imu.sim.detect(Bno08x::PICKUP, {1, 0, 0, 0}, 4);
    imu.sim.detect(Bno08x::STABILITY_DETECTOR, {2, 0});
    imu.sim.detect(Bno08x::FLIP, {1, 0});
    imu.sim.detect(Bno08x::TILT, {1, 0});
    ASSERT_TRUE(imu.runFor(100ms, count, o));
    std::vector<std::string> texts;
    for (robot::driver::ImuEvent e; imu.take(e);)
        texts.push_back(robot::driver::describe(e));
    const std::vector<std::string> expected = {
        "double tape +Z",    "secoué X Z", "pris en main (incliné)",
        "commence à bouger", "retourné",   "inclinaison changée"};
    EXPECT_EQ(texts, expected);
}

TEST(Fonctions, MouvementImportantReactiveApresChaqueDetection) {
    SimulatedImu imu;
    imu.setFeatures(features({"significant_motion"}));
    ASSERT_TRUE(imu.begin("", 0x4A));
    int count = 0, events = 0;
    Orientation o;
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(imu.runFor(150ms, count, o));
        imu.sim.detect(Bno08x::SIGNIFICANT_MOTION, {1, 0});
    }
    ASSERT_TRUE(imu.runFor(150ms, count, o));
    for (robot::driver::ImuEvent e; imu.take(e);)
        ++events;
    EXPECT_EQ(events, 3);
}

TEST(Fonctions, ReactiveesApresUnResetInattendu) {
    SimulatedImu imu;
    imu.setFeatures(features(ALL));
    ASSERT_TRUE(imu.begin("", 0x4A));
    int count = 0;
    Orientation o;
    ASSERT_TRUE(imu.runFor(300ms, count, o));
    imu.sim.reset();
    ASSERT_TRUE(imu.runFor(600ms, count, o));
    EXPECT_EQ(imu.sim.enabled.size(), ALL.size() + 1);
    EXPECT_EQ(imu.sim.set_count[Bno08x::SHAKE], 2);
}

TEST(Fonctions, CalibrationEtCapAZero) {
    SimulatedImu imu;
    EXPECT_FALSE(imu.saveCalibration()); // pas démarré
    ASSERT_TRUE(imu.begin("", 0x4A, Bno08x::GAME_ROTATION_VECTOR));
    EXPECT_TRUE(imu.saveCalibration());
    imu.sim.save_status = 1;
    EXPECT_FALSE(imu.saveCalibration());
    imu.sim.save_status = -1;
    EXPECT_FALSE(imu.saveCalibration());
    EXPECT_TRUE(imu.zeroYaw());
    const std::vector<uint8_t> expected = {0xF2, 4, 3, 0, 4, 1, 0, 0, 0, 0, 0, 0};
    EXPECT_EQ(imu.sim.last_command, expected);
}

TEST(Bno08x, BusInexistant) {
    Bno08x imu; // vrai accès matériel
    EXPECT_FALSE(imu.begin("/dev/i2c-inexistant", 0x4A));
    EXPECT_NE(imu.error().find("No such file"), std::string::npos);
}

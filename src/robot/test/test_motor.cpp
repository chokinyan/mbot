#include "robot/driver/hcsr04.hpp"
#include "robot/driver/mega_link.hpp"
#include "robot/motor/kinematics.hpp"

#include <cstring>
#include <functional>
#include <limits>

#include <fcntl.h>
#include <gtest/gtest.h>
#include <pty.h>
#include <unistd.h>

using namespace robot;
using namespace std::chrono_literals;

TEST(Kinematics, ValeursDeReference) {
    const auto t = motor::wheelTargets({0.3, 0.4});
    const double speed[6] = {0.3998, 0.3912, 0.3998, 0.2222, 0.2088, 0.2222};
    const double angle[6] = {12.26, 0, -12.26, 19.03, 0, -19.03};
    for (size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(t.speed[i], speed[i], 1e-4) << motor::WHEELS[i].name;
        EXPECT_NEAR(t.angle_deg[i], angle[i], 0.01) << motor::WHEELS[i].name;
    }
}

TEST(Kinematics, MarcheArriere) {
    const auto t = motor::wheelTargets({-0.3, 0.0});
    for (size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(t.speed[i], -0.3, 1e-9);
        EXPECT_NEAR(t.angle_deg[i], 0, 1e-9);
    }
}

TEST(Kinematics, Limites) {
    EXPECT_DOUBLE_EQ(motor::limit({5, 0}, 0.3).v, 0.3);
    EXPECT_DOUBLE_EQ(motor::limit({0, 1}, 0.3).omega, 0); // pas de rotation sur place
    EXPECT_DOUBLE_EQ(motor::limit({std::numeric_limits<double>::quiet_NaN(), 0}, 0.3).v, 0);
    for (const double v : {0.3, -0.3})
        for (const double omega : {9.0, -9.0}) {
            const auto t = motor::wheelTargets(motor::limit({v, omega}, 0.3));
            double steepest = 0;
            for (const double a : t.angle_deg)
                steepest = std::max(steepest, std::abs(a));
            EXPECT_NEAR(steepest, 30.0, 0.05);
        }
}

TEST(MegaDecoder, FluxCoupeEtAbime) {
    MegaState sent{};
    sent.ticks[5] = -123456;
    const auto good = driver::megaFrame(MEGA_STATE, &sent, sizeof sent);
    auto bad = good;
    bad[10] ^= 1;
    std::vector<uint8_t> stream = {0x00, 0xAA, 0xAA, 0x55};
    stream.insert(stream.end(), bad.begin(), bad.end());
    stream.insert(stream.end(), good.begin(), good.end());

    driver::MegaDecoder decoder;
    MegaState got{};
    for (size_t i = 0; i < stream.size(); ++i) {
        EXPECT_FALSE(decoder.take(got));
        decoder.feed(&stream[i], 1);
    }
    ASSERT_TRUE(decoder.take(got));
    EXPECT_EQ(got.ticks[5], -123456);
    EXPECT_EQ(decoder.badChecksums(), 1u);
}

namespace {

struct FakeMega {
    int master = -1, slave = -1;
    char path[64] = {};
    std::vector<uint8_t> bytes;
    FakeMega() {
        EXPECT_EQ(::openpty(&master, &slave, path, nullptr, nullptr), 0);
        ::fcntl(master, F_SETFL, O_NONBLOCK);
    }
    ~FakeMega() {
        ::close(master);
        ::close(slave);
    }
    // Dernière commande reçue dans ce qui est arrivé
    bool last(MegaCmd &cmd) {
        uint8_t chunk[512];
        ssize_t n;
        while ((n = ::read(master, chunk, sizeof chunk)) > 0)
            bytes.insert(bytes.end(), chunk, chunk + n);
        constexpr size_t SIZE = sizeof(MegaCmd) + 5;
        if (bytes.size() < SIZE)
            return false;
        const uint8_t *p = bytes.data() + bytes.size() - SIZE;
        std::memcpy(&cmd, p + 4, sizeof cmd);
        return driver::megaFrame(MEGA_CMD, &cmd, sizeof cmd) == std::vector<uint8_t>(p, p + SIZE);
    }
};

bool eventually(const std::function<bool()> &check) {
    for (int i = 0; i < 200; ++i) {
        if (check())
            return true;
        std::this_thread::sleep_for(10ms);
    }
    return false;
}

} // namespace

TEST(MegaLink, ConsignesPuisArretSiLesNodesSeTaisent) {
    FakeMega mega;
    MegaCmd cmd{};
    {
        driver::MegaLink link(mega.path, 115200, {1, 3, 4, 6});
        ASSERT_TRUE(eventually([&] { return mega.last(cmd); }));
        EXPECT_EQ(cmd.flags, 0); // rien demandé : moteurs non autorisés

        link.setAngle(3, -12.5);
        link.setAngle(6, 99); // butée
        ASSERT_TRUE(eventually([&] {
            for (int id = 1; id <= 6; ++id)
                link.setSpeed(id, id * 0.1);
            return mega.last(cmd) && cmd.flags == MEGA_CMD_ENABLE;
        }));
        EXPECT_EQ(cmd.speed_mm_s[0], 100);
        EXPECT_EQ(cmd.speed_mm_s[5], 600);
        EXPECT_EQ(cmd.angle_cdeg[1], -1250);
        EXPECT_EQ(cmd.angle_cdeg[3], 3000);

        // Plus de consigne : arrêt, même si la liaison continue d'émettre
        ASSERT_TRUE(eventually([&] { return mega.last(cmd) && cmd.flags == 0; }));
        EXPECT_EQ(cmd.speed_mm_s[5], 0);

        // Une seule roue oubliée suffit à tout arrêter
        for (int n = 0; n < 50; ++n) {
            for (int id = 1; id <= 5; ++id)
                link.setSpeed(id, 0.2);
            std::this_thread::sleep_for(10ms);
        }
        ASSERT_TRUE(mega.last(cmd));
        EXPECT_EQ(cmd.flags, 0);

        for (int id = 1; id <= 6; ++id)
            link.setSpeed(id, 0.2);
        ASSERT_TRUE(eventually([&] { return mega.last(cmd) && cmd.flags == MEGA_CMD_ENABLE; }));
    } // fermeture du programme en pleine marche
    ASSERT_TRUE(mega.last(cmd));
    EXPECT_EQ(cmd.flags, 0);
    EXPECT_EQ(cmd.speed_mm_s[0], 0);
}

TEST(MegaLink, EtatRecuPuisPerdu) {
    FakeMega mega;
    driver::MegaLink link(mega.path, 115200, {1, 3, 4, 6});
    ASSERT_TRUE(eventually([&] { return link.error().empty(); }));
    MegaState state{};
    EXPECT_FALSE(link.state(state));
    MegaState sent{};
    sent.ticks[0] = -42;
    const auto frame = driver::megaFrame(MEGA_STATE, &sent, sizeof sent);
    ASSERT_EQ(::write(mega.master, frame.data(), frame.size()), ssize_t(frame.size()));
    ASSERT_TRUE(eventually([&] { return link.state(state); }));
    EXPECT_EQ(state.ticks[0], -42);
    EXPECT_TRUE(eventually([&] { return !link.state(state); }));
}

TEST(HcSr04, Distance) {
    EXPECT_NEAR(driver::HcSr04::toMillimetres(1'749'000), 300, 1); // 30 cm
    EXPECT_EQ(driver::HcSr04::toMillimetres(38'000'000), 0u);      // sans obstacle
    EXPECT_EQ(driver::HcSr04::toMillimetres(50'000), 0u);          // trop près
}

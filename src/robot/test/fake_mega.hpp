#pragma once

#include "robot/driver/mega_link.hpp"

#include <chrono>
#include <cstring>
#include <functional>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <gtest/gtest.h>
#include <pty.h>
#include <unistd.h>

// Un Mega simulé, au bout d'un faux port série (path).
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
    // Envoie un état, comme le ferait le Mega
    void answer(const MegaState &state) {
        const auto frame = robot::driver::megaFrame(MEGA_STATE, &state, sizeof state);
        EXPECT_EQ(::write(master, frame.data(), frame.size()), ssize_t(frame.size()));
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
        return robot::driver::megaFrame(MEGA_CMD, &cmd, sizeof cmd) ==
               std::vector<uint8_t>(p, p + SIZE);
    }
};

inline bool eventually(const std::function<bool()> &check) {
    for (int i = 0; i < 200; ++i) {
        if (check())
            return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

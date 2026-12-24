#pragma once

#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

// BNO08x simulé, vu du bus I2C. Écrit d'après doc/IMU_BNO08X.md : il ne remplace pas un essai réel.
struct SimBno08x {
    using Clock = std::chrono::steady_clock;

    int16_t quat[4] = {3375, 2891, 5692, 14707}; // roll 30, pitch 10, yaw 45 degrés (Q14)
    bool present = true, mute = false;
    int boot_ms = 100;   // pendant ce temps, le capteur n'acquitte pas
    int resets = 0, features = 0;
    uint8_t report = 0;

    bool write(const uint8_t *d, size_t n) {
        if (!present || booting())
            return false;
        if (n == 5 && d[2] == 1 && d[4] == 1)
            reset();
        if (n == 21 && d[2] == 2 && d[4] == 0xFD) {
            ++features;
            report = d[5];
            interval_us_ = d[9] | d[10] << 8 | d[11] << 16;
            next_ = Clock::now();
            push(2, {0xFC, report});
        }
        return true;
    }

    bool read(uint8_t *d, size_t n) {
        if (!present || booting())
            return false;
        if (!mute && report && Clock::now() >= next_) {
            next_ += std::chrono::microseconds(interval_us_);
            pushMeasure();
        }
        std::memset(d, 0, n);
        if (queue_.empty())
            return true;
        const auto &p = queue_.front();
        std::memcpy(d, p.data(), n < p.size() ? n : p.size());
        if (n >= p.size()) // lire l'en-tête seul ne consomme pas le paquet
            queue_.pop_front();
        return true;
    }

    void reset() {
        ++resets;
        report = 0;
        queue_.clear();
        std::memset(seq_, 0, sizeof seq_);
        ready_ = Clock::now() + std::chrono::milliseconds(boot_ms);
        push(0, std::vector<uint8_t>(270, 0x42)); // annonce, longue
        push(1, {1});
        push(2, {0xF1, 0, 0x84, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    }

    void push(uint8_t channel, std::vector<uint8_t> payload) {
        const size_t n = payload.size() + 4;
        payload.insert(payload.begin(), {static_cast<uint8_t>(n), static_cast<uint8_t>(n >> 8),
                                         channel, seq_[channel]++});
        queue_.push_back(payload);
    }

    void pushMeasure() {
        std::vector<uint8_t> p = {0xFB, 120, 0, 0, 0, report, report_seq_++, 3, 20};
        for (const int16_t v : quat) {
            p.push_back(static_cast<uint8_t>(v));
            p.push_back(static_cast<uint8_t>(v >> 8));
        }
        if (report == 0x05)
            p.insert(p.end(), {0xCD, 0});
        push(3, p);
    }

  private:
    bool booting() const { return Clock::now() < ready_; }

    std::deque<std::vector<uint8_t>> queue_;
    uint8_t seq_[8] = {}, report_seq_ = 0;
    int interval_us_ = 20000;
    Clock::time_point ready_{}, next_{};
};

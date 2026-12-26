#pragma once

#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <map>
#include <set>
#include <vector>

// BNO08x simulé, vu du bus I2C. Écrit d'après doc/IMU_BNO08X.md : il ne remplace pas un essai réel.
struct SimBno08x {
    using Clock = std::chrono::steady_clock;

    int16_t quat[4] = {3375, 2891, 5692, 14707}; // roll 30, pitch 10, yaw 45 degrés (Q14)
    bool present = true, mute = false;
    int boot_ms = 100; // pendant ce temps, le capteur n'acquitte pas
    int resets = 0, features = 0;
    uint8_t report = 0;                  // rapport d'orientation activé
    std::map<uint8_t, uint32_t> enabled; // toutes les fonctions : numéro -> intervalle
    std::set<uint8_t> unsupported;
    std::map<uint8_t, int> set_count;
    int16_t gyro[3] = {}, accel[3] = {}; // Q9 et Q8
    std::vector<uint8_t> last_command;
    int save_status = 0; // réponse à l'enregistrement de la calibration, -1 = silence

    bool write(const uint8_t *d, size_t n) {
        if (!present || booting())
            return false;
        if (n == 5 && d[2] == 1 && d[4] == 1)
            reset();
        if (n == 21 && d[2] == 2 && d[4] == 0xFD) {
            ++features;
            const uint8_t id = d[5];
            ++set_count[id];
            const int interval = d[9] | d[10] << 8 | d[11] << 16;
            if (!unsupported.count(id))
                enabled[id] = static_cast<uint32_t>(interval);
            if (id == 0x05 || id == 0x08) {
                report = id;
                interval_us_ = interval;
                next_ = Clock::now();
            }
        }
        if (n == 6 && d[2] == 2 && d[4] == 0xFE) { // cette fonction est-elle active ?
            const uint32_t interval = enabled.count(d[5]) ? enabled[d[5]] : 0;
            std::vector<uint8_t> p(17);
            p[0] = 0xFC;
            p[1] = d[5];
            for (int i = 0; i < 4; ++i)
                p[5 + i] = static_cast<uint8_t>(interval >> (8 * i));
            push(2, p);
        }
        if (n == 16 && d[2] == 2 && d[4] == 0xF2) {
            last_command.assign(d + 4, d + 16);
            if (d[6] == 6 && save_status >= 0) {
                std::vector<uint8_t> p(16);
                p[0] = 0xF1;
                p[2] = 6;
                p[3] = d[5];
                p[5] = static_cast<uint8_t>(save_status);
                push(2, p);
            }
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
        enabled.clear();
        queue_.clear();
        std::memset(seq_, 0, sizeof seq_);
        ready_ = Clock::now() + std::chrono::milliseconds(boot_ms);
        push(0, std::vector<uint8_t>(270, 0x42)); // annonce, longue
        push(1, {1});
        push(2, {0xF1, 0, 0x84, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    }

    void push(uint8_t channel, std::vector<uint8_t> payload) {
        const size_t n = payload.size() + 4;
        payload.insert(payload.begin(), {static_cast<uint8_t>(n & 0xFF),
                                         static_cast<uint8_t>(n >> 8), channel, seq_[channel]++});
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
        for (const uint8_t id : {uint8_t{0x02}, uint8_t{0x04}}) {
            if (!enabled.count(id))
                continue;
            p.insert(p.end(), {id, 0, 3, 0});
            for (const int16_t v : id == 0x02 ? gyro : accel) {
                p.push_back(static_cast<uint8_t>(v));
                p.push_back(static_cast<uint8_t>(v >> 8));
            }
        }
        push(3, p);
    }

    // Rapport d'un détecteur : rien ne sort s'il n'est pas activé.
    void detect(uint8_t id, std::vector<uint8_t> data, uint8_t channel = 3) {
        if (!enabled.count(id))
            return;
        data.insert(data.begin(), {0xFB, 0, 0, 0, 0, id, 0, 3, 0});
        push(channel, data);
        if (id == 0x12)
            enabled.erase(id); // une seule détection, puis il s'éteint
    }

  private:
    bool booting() const { return Clock::now() < ready_; }

    std::deque<std::vector<uint8_t>> queue_;
    uint8_t seq_[8] = {}, report_seq_ = 0;
    int interval_us_ = 20000;
    Clock::time_point ready_{}, next_{};
};

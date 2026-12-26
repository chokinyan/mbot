/**
 * @file bno08x.cpp
 * @brief Driver I2C de l'IMU BNO08x : protocole SHTP / SH-2.
 */
#include "robot/driver/bno08x.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <thread>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

namespace robot::driver {

namespace {

// Canaux SHTP
constexpr uint8_t CH_EXEC = 1;    ///< Redémarrage.
constexpr uint8_t CH_CONTROL = 2; ///< Réglages et commandes.
constexpr uint8_t CH_INPUT = 3;   ///< Mesures.
constexpr uint8_t CH_WAKE = 4;    ///< Mesures des fonctions « réveil », même format.

// Canal 1
constexpr uint8_t EXEC_RESET = 0x01;          ///< Demande de redémarrage.
constexpr uint8_t EXEC_RESET_COMPLETE = 0x01; ///< Redémarrage terminé.

// Canal 2
constexpr uint8_t ID_SET_FEATURE = 0xFD;       ///< Activer une fonction.
constexpr uint8_t ID_GET_FEATURE = 0xFE;       ///< Demander ses réglages actuels.
constexpr uint8_t ID_FEATURE_RESPONSE = 0xFC;  ///< Réponse à la demande précédente.
constexpr uint8_t ID_COMMAND = 0xF2;           ///< Envoyer une commande.
constexpr uint8_t ID_COMMAND_RESPONSE = 0xF1;  ///< Résultat d'une commande.
constexpr uint8_t CMD_TARE = 0x03;             ///< Commande : remise à zéro.
constexpr uint8_t CMD_SAVE_CALIBRATION = 0x06; ///< Commande : garder la calibration.
constexpr uint8_t AXIS_Z = 0x04;               ///< Remise à zéro du cap seulement.

constexpr size_t MAX_EVENTS = 32; ///< Au-delà, le plus ancien événement est oublié.

// Canaux 3 et 4 : heures
constexpr uint8_t ID_BASE_TIMESTAMP = 0xFB;   ///< Heure de référence du paquet.
constexpr uint8_t ID_TIMESTAMP_REBASE = 0xFA; ///< Décale cette référence.

constexpr size_t MAX_RECEIVE = 1024; ///< Plus grand paquet accepté (bibliothèque Ceva).
constexpr size_t MAX_SEND = 128;     ///< Plus grand paquet envoyé (bibliothèque Ceva).

/**
 * @brief Lit un entier de 16 bits, octet de poids faible en premier.
 * @param p premier octet.
 * @return la valeur.
 */
uint16_t u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
/**
 * @brief Lit un entier signé de 16 bits, octet de poids faible en premier.
 * @param p premier octet.
 * @return la valeur.
 */
int16_t s16(const uint8_t *p) { return static_cast<int16_t>(u16(p)); }
/**
 * @brief Lit un entier signé de 32 bits, octet de poids faible en premier.
 * @param p premier octet.
 * @return la valeur.
 */
int32_t s32(const uint8_t *p) {
    return static_cast<int32_t>(static_cast<uint32_t>(u16(p)) |
                                (static_cast<uint32_t>(u16(p + 2)) << 16));
}

/// @brief Une fonction et son nom dans robot.yaml.
struct NamedFeature {
    const char *name;   ///< Nom.
    ImuFeature feature; ///< Numéro et réglages.
};
/// Toutes les fonctions proposées. En ajouter une : la mettre ici, puis la décoder dans
/// onFeature().
constexpr NamedFeature FEATURES[] = {
    {"gyro", {Bno08x::GYROSCOPE, 20000, 0}},
    {"acceleration", {Bno08x::LINEAR_ACCELERATION, 20000, 0}},
    {"stability", {Bno08x::STABILITY_CLASSIFIER, 100000, 0}},
    {"stability_change", {Bno08x::STABILITY_DETECTOR, 50000, 0}},
    {"tap", {Bno08x::TAP, 50000, 0}},
    {"shake", {Bno08x::SHAKE, 50000, 0}},
    {"flip", {Bno08x::FLIP, 50000, 0}},
    {"pickup", {Bno08x::PICKUP, 50000, 0}},
    {"tilt", {Bno08x::TILT, 50000, 0}},
    {"significant_motion", {Bno08x::SIGNIFICANT_MOTION, 50000, 0}},
    {"steps", {Bno08x::STEP_COUNTER, 500000, 0}},
    {"activity", {Bno08x::ACTIVITY, 1000000, 0x1F}}, // masque des activités recherchées
    {"sleep", {Bno08x::SLEEP, 1000000, 0}},
    {"pocket", {Bno08x::POCKET, 100000, 0}},
    {"circle", {Bno08x::CIRCLE, 100000, 0}},
};

/**
 * @brief Longueur d'un rapport. Le paquet ne la donne pas : il faut la connaître pour trouver le
 * suivant.
 * @param id numéro du rapport SH-2.
 * @return la longueur en octets, 0 si le rapport est inconnu.
 */
size_t reportLength(uint8_t id) {
    switch (id) {
    case ID_BASE_TIMESTAMP:
    case ID_TIMESTAMP_REBASE:
        return 5;
    case 0x01: // accéléromètre
    case 0x02: // gyroscope
    case 0x03: // magnétomètre
    case 0x04: // accélération linéaire
    case 0x06: // gravité
        return 10;
    case Bno08x::GAME_ROTATION_VECTOR:
        return 12;
    case Bno08x::ROTATION_VECTOR:
    case 0x09: // rotation géomagnétique
        return 14;
    case 0x28: // rotation stabilisée
        return 14;
    case 0x07: // gyroscope non calibré
    case 0x0F: // magnétomètre non calibré
    case 0x14: // valeurs brutes
    case 0x15:
    case 0x16:
    case Bno08x::ACTIVITY:
        return 16;
    case Bno08x::STEP_COUNTER:
    case 0x29: // rotation stabilisée sans magnétomètre
        return 12;
    case 0x0A: // pression
    case 0x0B: // lumière
    case 0x18: // un pas
    case Bno08x::PICKUP:
        return 8;
    case 0x0C: // humidité
    case 0x0D: // proximité
    case 0x0E: // température
    case Bno08x::SIGNIFICANT_MOTION:
    case Bno08x::STABILITY_CLASSIFIER:
    case Bno08x::SHAKE:
    case Bno08x::FLIP:
    case Bno08x::STABILITY_DETECTOR:
    case Bno08x::SLEEP:
    case Bno08x::TILT:
    case Bno08x::POCKET:
    case Bno08x::CIRCLE:
    case 0x23: // rythme cardiaque
        return 6;
    case Bno08x::TAP:
        return 5;
    default:
        return 0;
    }
}

} // namespace

void quaternionToEuler(double w, double x, double y, double z, double &roll, double &pitch,
                       double &yaw) {
    roll = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    pitch = std::asin(std::clamp(2 * (w * y - z * x), -1.0, 1.0));
    yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

bool imuFeature(const std::string &name, ImuFeature &out) {
    for (const auto &f : FEATURES) {
        if (name == f.name) {
            out = f.feature;
            return true;
        }
    }
    return false;
}

const char *imuFeatureName(uint8_t id) {
    for (const auto &f : FEATURES)
        if (f.feature.id == id)
            return f.name;
    return "?";
}

std::string describe(const ImuEvent &event) {
    const uint16_t v = event.value;
    switch (event.id) {
    case Bno08x::TAP: {
        std::string text = v & 0x40 ? "double tape" : "tape"; // puis axe et sens
        if (v & 0x01)
            text += v & 0x02 ? " +X" : " -X";
        if (v & 0x04)
            text += v & 0x08 ? " +Y" : " -Y";
        if (v & 0x10)
            text += v & 0x20 ? " +Z" : " -Z";
        return text;
    }
    case Bno08x::SHAKE:
        return std::string("secoué") + (v & 1 ? " X" : "") + (v & 2 ? " Y" : "") +
               (v & 4 ? " Z" : "");
    case Bno08x::FLIP:
        return "retourné";
    case Bno08x::PICKUP: // bit 0 : incliné ; bit 1 : arrêté, normal aussi pour un rover qui freine
        return v & 1 ? "pris en main (incliné)" : "arrêté après un mouvement";
    case Bno08x::STABILITY_DETECTOR:
        return v & 2 ? "commence à bouger" : "devenu stable";
    case Bno08x::SIGNIFICANT_MOTION:
        return "mouvement important";
    case Bno08x::TILT:
        return "inclinaison changée";
    default:
        return std::string(imuFeatureName(event.id)) + " " + std::to_string(v);
    }
}

Bno08x::~Bno08x() {
    if (fd_ >= 0)
        ::close(fd_);
}

// ---- Bus ------------------------------------------------------------------------------

bool Bno08x::busOpen(const std::string &device, int address) {
    fd_ = ::open(device.c_str(), O_RDWR | O_CLOEXEC);
    return fd_ >= 0 && ::ioctl(fd_, I2C_SLAVE, address) >= 0;
}

void Bno08x::busClose() {
    if (fd_ >= 0)
        ::close(fd_);
    fd_ = -1;
}

bool Bno08x::busRead(uint8_t *data, size_t n) {
    return ::read(fd_, data, n) == static_cast<ssize_t>(n);
}

bool Bno08x::busWrite(const uint8_t *data, size_t n) {
    return ::write(fd_, data, n) == static_cast<ssize_t>(n);
}

// ---- Utilisation ----------------------------------------------------------------------

bool Bno08x::begin(const std::string &device, int address, uint8_t report, uint32_t interval_us) {
    end(); // repartir de zéro, même après une session précédente
    report_ = report;
    interval_us_ = interval_us;
    if (!busOpen(device, address))
        return fail("ouverture de " + device + " : " + std::strerror(errno));

    // Un redémarrage met le capteur dans un état connu, quoi qu'il faisait avant
    const uint8_t reset = EXEC_RESET;
    if (!send(CH_EXEC, &reset, 1))
        return fail(std::string("le capteur ne répond pas : ") + std::strerror(errno));
    if (!waitFor(1500, [this] { return reset_done_; }))
        return fail("pas de « reset terminé » reçu");
    waitFor(50, [] { return false; }); // vider les messages de démarrage

    if (!enable({report_, interval_us_, 0}))
        return fail("activation du rapport refusée");
    ++yaw_reference_;
    fresh_ = false; // ne pas prendre une ancienne mesure pour la première
    if (!waitFor(1500, [this] { return fresh_; }))
        return fail("aucune mesure reçue après activation");
    queueFeatures(); // le reste s'active dans poll(), sans retarder l'orientation
    running_ = true;
    return true;
}

void Bno08x::end() {
    busClose();
    running_ = reset_done_ = fresh_ = report_seq_ok_ = false;
    motion_ = {};
    events_.clear();
    to_enable_.clear();
    to_confirm_.clear();
    confirmed_.clear();
    errors_in_a_row_ = 0;
    std::fill(std::begin(seq_out_), std::end(seq_out_), uint8_t{0});
    last_measure_ = Clock::now();
}

bool Bno08x::poll() {
    for (int n = 0; n < 32; ++n) { // borné : on rend toujours la main
        Packet p;
        const Read r = receive(p);
        if (r == Read::Nothing)
            break;
        if (r == Read::Error) {
            // Une erreur isolée est normale (capteur occupé ou en redémarrage).
            if (errors_in_a_row_ >= 3 && Clock::now() - first_error_ > 500ms) {
                error_ = "bus I2C en erreur";
                return false;
            }
            return true;
        }
        handle(p);
    }
    sendPending();
    return true;
}

bool Bno08x::take(Orientation &out) {
    if (!fresh_)
        return false;
    fresh_ = false;
    out = orientation_;
    return true;
}

bool Bno08x::take(ImuEvent &out) {
    if (events_.empty())
        return false;
    out = events_.front();
    events_.pop_front();
    return true;
}

double Bno08x::secondsSinceMeasure() const {
    return std::chrono::duration<double>(Clock::now() - last_measure_).count();
}

// ---- Paquets SHTP ---------------------------------------------------------------------

bool Bno08x::fail(const std::string &message) {
    error_ = message;
    end();
    return false;
}

bool Bno08x::send(uint8_t channel, const uint8_t *payload, size_t n) {
    // En-tête SHTP : longueur totale (2 octets), canal, numéro de séquence
    uint8_t packet[MAX_SEND];
    if (n + 4 > sizeof packet)
        return false;
    packet[0] = static_cast<uint8_t>(n + 4);
    packet[1] = 0;
    packet[2] = channel;
    packet[3] = seq_out_[channel];
    std::memcpy(packet + 4, payload, n);
    for (int attempt = 0; attempt < 5; ++attempt) { // le capteur peut refuser s'il est occupé
        if (busWrite(packet, n + 4)) {
            ++seq_out_[channel];
            return true;
        }
        const int saved = errno;
        std::this_thread::sleep_for(10ms);
        errno = saved;
    }
    return false;
}

Bno08x::Read Bno08x::receive(Packet &p) {
    const auto error = [this] {
        ++stats_.bus_errors;
        if (errors_in_a_row_++ == 0)
            first_error_ = Clock::now();
        return Read::Error;
    };

    // 1) l'en-tête seul, pour connaître la longueur (bit 15 = continuation)
    uint8_t header[4];
    if (!busRead(header, sizeof header))
        return error();
    const size_t length = u16(header) & 0x7FFF;
    if (length == 0) {
        errors_in_a_row_ = 0;
        return Read::Nothing;
    }
    if (length < 4 || length > MAX_RECEIVE)
        return error();

    // 2) le paquet entier : le capteur répète l'en-tête
    buffer_.resize(length);
    if (!busRead(buffer_.data(), length))
        return error();
    const size_t actual = u16(buffer_.data()) & 0x7FFF;
    if (actual < 4 || actual > length)
        return error();

    errors_in_a_row_ = 0;
    p.channel = buffer_[2];
    p.payload.assign(buffer_.begin() + 4, buffer_.begin() + static_cast<std::ptrdiff_t>(actual));
    return Read::Packet;
}

// ---- Activation des fonctions et commandes --------------------------------------------

bool Bno08x::enable(const ImuFeature &feature) {
    uint8_t p[17] = {};
    p[0] = ID_SET_FEATURE;
    p[1] = feature.id;
    // Octets 2 à 4 et 9 à 12 à zéro : pas de seuil de changement, pas d'envoi groupé
    for (int i = 0; i < 4; ++i) {
        p[5 + i] = static_cast<uint8_t>(feature.interval_us >> (8 * i));
        p[13 + i] = static_cast<uint8_t>(feature.config >> (8 * i));
    }
    return send(CH_CONTROL, p, sizeof p);
}

void Bno08x::queueFeatures() {
    to_enable_.assign(features_.begin(), features_.end());
    to_confirm_.clear();
    for (const auto &feature : features_)
        to_confirm_.push_back(feature.id);
}

// Un seul envoi par poll() : la lecture des mesures ne prend pas de retard.
void Bno08x::sendPending() {
    if (!to_enable_.empty()) {
        if (enable(to_enable_.front()))
            to_enable_.pop_front();
    } else if (!to_confirm_.empty()) {
        const uint8_t request[2] = {ID_GET_FEATURE, to_confirm_.front()};
        if (send(CH_CONTROL, request, sizeof request))
            to_confirm_.pop_front();
    }
}

bool Bno08x::command(uint8_t id, uint8_t p0, uint8_t p1, uint8_t p2) {
    if (!running_)
        return false;
    const uint8_t p[12] = {ID_COMMAND, ++command_seq_, id, p0, p1, p2};
    command_status_ = -1;
    return send(CH_CONTROL, p, sizeof p);
}

bool Bno08x::saveCalibration() {
    return command(CMD_SAVE_CALIBRATION) &&
           waitFor(1000, [this] { return command_status_ >= 0; }) && command_status_ == 0;
}

bool Bno08x::zeroYaw() { // le capteur ne répond pas à cette commande
    if (!command(CMD_TARE, 0, AXIS_Z, report_ == GAME_ROTATION_VECTOR ? 1 : 0))
        return false;
    // Des mesures d'avant la remise à zéro sont encore en route : les jeter
    waitFor(100, [] { return false; });
    fresh_ = false;
    ++yaw_reference_;
    return true;
}

// ---- Réception ------------------------------------------------------------------------

template <typename Done> bool Bno08x::waitFor(int timeout_ms, Done done) {
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!done()) {
        if (Clock::now() > deadline)
            return false;
        Packet p;
        if (receive(p) == Read::Packet)
            handle(p);
        else
            std::this_thread::sleep_for(3ms);
    }
    return true;
}

void Bno08x::handle(const Packet &p) {
    ++stats_.packets;
    if (p.channel == CH_INPUT || p.channel == CH_WAKE) {
        parseReports(p.payload);
    } else if (p.channel == CH_CONTROL) {
        parseControl(p.payload);
    } else if (p.channel == CH_EXEC && p.payload.size() == 1 &&
               p.payload[0] == EXEC_RESET_COMPLETE) {
        reset_done_ = true;
        report_seq_ok_ = false;
        if (running_) {
            ++stats_.resets;
            ++yaw_reference_; // sans magnétomètre, le cap repart de zéro
            queueFeatures();  // le capteur a redémarré seul : il a perdu sa configuration
            to_enable_.push_front({report_, interval_us_, 0});
        }
    }
}

void Bno08x::parseControl(const std::vector<uint8_t> &data) {
    if (data.empty())
        return;
    if (data[0] == ID_FEATURE_RESPONSE && data.size() >= 17) {
        if (s32(&data[5]) != 0) // intervalle 0 : fonction inactive
            confirmed_.insert(data[1]);
    } else if (data[0] == ID_COMMAND_RESPONSE && data.size() >= 16) {
        if (data[2] == CMD_SAVE_CALIBRATION && data[3] == command_seq_)
            command_status_ = data[5];
    }
}

// Un paquet des canaux 3 et 4 contient un ou plusieurs rapports collés.
void Bno08x::parseReports(const std::vector<uint8_t> &data) {
    int64_t reference = 0; // unité : 100 µs
    for (size_t pos = 0; pos < data.size();) {
        const uint8_t *r = &data[pos]; // r[0] numéro, r[1] séquence, r[2] état, r[3] délai
        const size_t length = reportLength(r[0]);
        if (length == 0 || pos + length > data.size()) { // continuer décalerait tout
            ++stats_.unknown_reports;
            return;
        }
        if (r[0] == ID_BASE_TIMESTAMP)
            reference = -static_cast<int64_t>(s32(r + 1));
        else if (r[0] == ID_TIMESTAMP_REBASE)
            reference += s32(r + 1);
        else if (r[0] == report_)
            onQuaternion(r, reference);
        else
            onFeature(r);
        pos += length;
    }
}

void Bno08x::onFeature(const uint8_t *r) {
    // Range un événement ; la valeur 0 veut dire « rien détecté »
    const auto event = [&](uint16_t value) {
        if (value == 0)
            return;
        if (events_.size() >= MAX_EVENTS)
            events_.pop_front();
        events_.push_back({r[0], value});
    };
    switch (r[0]) {
    case GYROSCOPE: // virgule fixe Q9
        for (int i = 0; i < 3; ++i)
            motion_.gyro[i] = s16(r + 4 + 2 * i) / 512.0;
        break;
    case LINEAR_ACCELERATION: // Q8
        for (int i = 0; i < 3; ++i)
            motion_.accel[i] = s16(r + 4 + 2 * i) / 256.0;
        break;
    case STABILITY_CLASSIFIER:
        motion_.stability = r[4];
        break;
    case STEP_COUNTER:
        motion_.steps = u16(r + 8);
        break;
    case ACTIVITY:
        motion_.activity = r[5];
        break;
    case TAP:
    case SLEEP:
        event(r[4]);
        break;
    case SIGNIFICANT_MOTION: // s'éteint après chaque détection : le réactiver
        event(u16(r + 4));
        for (const auto &feature : features_)
            if (feature.id == SIGNIFICANT_MOTION)
                to_enable_.push_back(feature);
        break;
    case SHAKE:
    case FLIP:
    case PICKUP:
    case STABILITY_DETECTOR:
    case TILT:
    case POCKET:
    case CIRCLE:
        event(u16(r + 4));
        break;
    default:
        break;
    }
}

void Bno08x::onQuaternion(const uint8_t *r, int64_t reference) {
    // Le numéro de séquence augmente de 1 à chaque rapport : un trou = des rapports perdus
    if (report_seq_ok_)
        stats_.lost_reports += static_cast<uint8_t>(r[1] - last_report_seq_ - 1);
    last_report_seq_ = r[1];
    report_seq_ok_ = true;

    const double x = s16(r + 4) / 16384.0, y = s16(r + 6) / 16384.0; // virgule fixe Q14
    const double z = s16(r + 8) / 16384.0, w = s16(r + 10) / 16384.0;
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (std::fabs(norm - 1.0) > 0.02) { // un quaternion d'orientation a une norme de 1
        ++stats_.bad_reports;
        return;
    }

    Orientation &o = orientation_;
    o.qx = x / norm;
    o.qy = y / norm;
    o.qz = z / norm;
    o.qw = w / norm;
    double roll, pitch, yaw;
    quaternionToEuler(o.qw, o.qx, o.qy, o.qz, roll, pitch, yaw);
    o.roll_deg = roll * 180.0 / M_PI;
    o.pitch_deg = pitch * 180.0 / M_PI;
    o.yaw_deg = yaw * 180.0 / M_PI;
    o.accuracy = r[2] & 0x03;
    o.yaw_reference = yaw_reference_;
    // Heure de mesure = référence du paquet + délai du rapport (14 bits), en centaines de µs
    const int64_t delay = ((r[2] & 0xFC) << 6) + r[3];
    o.offset_us = (reference + delay) * 100;
    if (o.offset_us > 0 || o.offset_us < -1000000) // incohérent : on garde l'heure de réception
        o.offset_us = 0;
    o.received = last_measure_ = Clock::now();
    fresh_ = true;
}

} // namespace robot::driver

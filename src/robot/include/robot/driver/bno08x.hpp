#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <set>
#include <string>
#include <utility>
#include <vector>

// Driver I2C du BNO08x (protocole SHTP / SH-2), sans ROS. Voir doc/IMU_BNO08X.md.
// Toutes les fonctions peuvent attendre le capteur : à utiliser depuis un thread dédié.
namespace robot::driver {

struct Orientation {
    double qx = 0, qy = 0, qz = 0, qw = 1;             // quaternion normalisé
    double roll_deg = 0, pitch_deg = 0, yaw_deg = 0;   // convention ROS (Z-Y-X)
    uint8_t accuracy = 0;                              // 0 (inutilisable) à 3 (haute)
    int64_t offset_us = 0;                             // heure de mesure = réception + offset_us
    std::chrono::steady_clock::time_point received{};
};

// Une fonction du capteur à activer, en plus de l'orientation.
struct ImuFeature {
    uint8_t id = 0; // numéro du rapport SH-2
    uint32_t interval_us = 0;
    uint32_t config = 0; // propre à la fonction, 0 en général
};

// Dernières valeurs reçues, zéro si la fonction n'est pas activée.
struct ImuMotion {
    double gyro[3] = {};  // rad/s
    double accel[3] = {}; // m/s², sans la gravité
    uint8_t stability = 0; // 0 inconnu, 1 posé, 2 immobile, 3 stable, 4 en mouvement
    uint8_t activity = 0;  // 0 inconnu, 1 véhicule, 2 vélo, 3 à pied, 4 immobile, 5 penché, 6 marche, 7 course
    uint16_t steps = 0;
};

// Ce qu'un détecteur vient de signaler.
struct ImuEvent {
    uint8_t id = 0;     // numéro du rapport SH-2
    uint16_t value = 0; // détail, propre à chaque détecteur
};

// Fonction d'après son nom (« tap », « shake »...). Faux si le nom est inconnu.
bool imuFeature(const std::string &name, ImuFeature &out);
// Nom d'une fonction, « ? » si inconnue.
const char *imuFeatureName(uint8_t id);
// Phrase courte décrivant l'événement.
std::string describe(const ImuEvent &event);

struct ImuStats {
    uint32_t packets = 0, lost_reports = 0, bad_reports = 0, unknown_reports = 0;
    uint32_t bus_errors = 0, resets = 0;
};

// Quaternion -> angles en radians, ordre Z-Y-X.
void quaternionToEuler(double w, double x, double y, double z, double &roll, double &pitch,
                       double &yaw);

class Bno08x {
  public:
    static constexpr uint8_t ROTATION_VECTOR = 0x05;      // avec magnétomètre : cap absolu
    static constexpr uint8_t GAME_ROTATION_VECTOR = 0x08; // sans magnétomètre : cap relatif
    static constexpr uint8_t GYROSCOPE = 0x02, LINEAR_ACCELERATION = 0x04;
    static constexpr uint8_t TAP = 0x10, STEP_COUNTER = 0x11, SIGNIFICANT_MOTION = 0x12;
    static constexpr uint8_t STABILITY_CLASSIFIER = 0x13, SHAKE = 0x19, FLIP = 0x1A, PICKUP = 0x1B;
    static constexpr uint8_t STABILITY_DETECTOR = 0x1C, ACTIVITY = 0x1E, SLEEP = 0x1F, TILT = 0x20;
    static constexpr uint8_t POCKET = 0x21, CIRCLE = 0x22;

    Bno08x() = default;
    virtual ~Bno08x();
    Bno08x(const Bno08x &) = delete;
    Bno08x &operator=(const Bno08x &) = delete;

    // Fonctions à activer en plus de l'orientation. À appeler avant begin().
    void setFeatures(std::vector<ImuFeature> features) { features_ = std::move(features); }
    const std::vector<ImuFeature> &features() const { return features_; }

    // Ouvre le bus, redémarre le capteur, active le rapport et attend la première mesure.
    bool begin(const std::string &device, int address, uint8_t report = ROTATION_VECTOR,
               uint32_t interval_us = 20000);
    void end();

    // Lit tout ce qui est disponible. Faux si le bus est en erreur depuis trop longtemps.
    bool poll();
    // Donne la dernière mesure, une seule fois par nouvelle mesure.
    bool take(Orientation &out);
    // Donne le plus ancien événement en attente.
    bool take(ImuEvent &out);
    const ImuMotion &motion() const { return motion_; }
    // Le capteur a-t-il confirmé que cette fonction est active ?
    bool confirmed(uint8_t id) const { return confirmed_.count(id) != 0; }

    // Enregistre la calibration dans le capteur ; attend sa réponse (1 s au plus).
    bool saveCalibration();
    // Le cap actuel devient zéro, jusqu'au prochain redémarrage du capteur.
    bool zeroYaw();

    // Temps écoulé depuis la dernière mesure (ou depuis begin()).
    double secondsSinceMeasure() const;

    const ImuStats &stats() const { return stats_; }
    const std::string &error() const { return error_; }

  protected:
    // Accès au bus, remplaçables par un capteur simulé dans les tests.
    virtual bool busOpen(const std::string &device, int address);
    virtual void busClose();
    virtual bool busRead(uint8_t *data, size_t n);
    virtual bool busWrite(const uint8_t *data, size_t n);

  private:
    struct Packet {
        uint8_t channel = 0;
        std::vector<uint8_t> payload; // sans l'en-tête de 4 octets
    };
    enum class Read { Packet, Nothing, Error };

    bool fail(const std::string &message);
    bool send(uint8_t channel, const uint8_t *payload, size_t n);
    Read receive(Packet &p);
    bool enable(const ImuFeature &feature);
    void queueFeatures();
    void sendPending();
    bool command(uint8_t id, uint8_t p0 = 0, uint8_t p1 = 0, uint8_t p2 = 0);
    template <typename Done> bool waitFor(int timeout_ms, Done done);
    void handle(const Packet &p);
    void parseReports(const std::vector<uint8_t> &data);
    void parseControl(const std::vector<uint8_t> &data);
    void onFeature(const uint8_t *r);
    void onQuaternion(const uint8_t *r, int64_t reference);

    int fd_ = -1;
    uint8_t report_ = ROTATION_VECTOR;
    uint32_t interval_us_ = 20000;
    uint8_t seq_out_[8] = {};
    uint8_t last_report_seq_ = 0;
    bool report_seq_ok_ = false;
    bool running_ = false, reset_done_ = false, fresh_ = false;
    int errors_in_a_row_ = 0;
    std::chrono::steady_clock::time_point first_error_{}, last_measure_{};
    Orientation orientation_;
    ImuMotion motion_;
    std::deque<ImuEvent> events_;
    std::vector<ImuFeature> features_;
    std::deque<ImuFeature> to_enable_;   // à activer, une par poll()
    std::deque<uint8_t> to_confirm_;     // à demander au capteur
    std::set<uint8_t> confirmed_;
    uint8_t command_seq_ = 0;
    int command_status_ = -1;            // -1 : pas encore de réponse
    ImuStats stats_;
    std::string error_;
    std::vector<uint8_t> buffer_;
};

} // namespace robot::driver

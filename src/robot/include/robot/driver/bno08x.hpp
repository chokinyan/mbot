/**
 * @file bno08x.hpp
 * @brief Driver I2C de l'IMU BNO08x, sans ROS.
 */
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <set>
#include <string>
#include <utility>
#include <vector>

/// @brief Les pilotes du matériel : I2C, port série, GPIO. Aucun ne dépend de ROS.
namespace robot::driver {

/**
 * @brief Une mesure d'orientation, sous deux formes : quaternion et angles.
 *
 * Le quaternion est ce que donne la puce. Les angles en sont déduits (convention ROS, ordre Z-Y-X)
 * : plus lisibles, mais instables quand le rover pointe vers le ciel (pitch proche de 90 degrés).
 */
struct Orientation {
    double qx = 0;        ///< Quaternion normalisé, x.
    double qy = 0;        ///< Quaternion normalisé, y.
    double qz = 0;        ///< Quaternion normalisé, z.
    double qw = 1;        ///< Quaternion normalisé, partie réelle.
    double roll_deg = 0;  ///< Roulis : penché sur le côté.
    double pitch_deg = 0; ///< Tangage : nez en bas (+) ou en haut (-).
    double yaw_deg = 0;   ///< Cap : + = vers la gauche.
    uint8_t accuracy = 0; ///< Précision, de 0 (inutilisable) à 3 (haute).
    /// Change quand l'origine du cap change (redémarrage du capteur, zeroYaw()) : deux caps ne sont
    /// comparables que si leur référence est la même.
    uint8_t yaw_reference = 0;
    int64_t offset_us = 0; ///< Heure de la mesure = réception + offset_us (négatif).
    std::chrono::steady_clock::time_point received{}; ///< Heure de réception.
};

/// @brief Une fonction du capteur à activer, en plus de l'orientation.
struct ImuFeature {
    uint8_t id = 0;           ///< Numéro du rapport SH-2.
    uint32_t interval_us = 0; ///< Temps voulu entre deux rapports, en µs.
    uint32_t config = 0;      ///< Propre à la fonction, 0 en général
};

/// @brief Dernières valeurs reçues, zéro si la fonction n'est pas activée.
struct ImuMotion {
    double gyro[3] = {};   ///< Vitesse de rotation autour de x, y, z, en rad/s.
    double accel[3] = {};  ///< Accélération selon x, y, z, en m/s², sans la gravité.
    uint8_t stability = 0; ///< 0 inconnu, 1 posé, 2 immobile, 3 stable, 4 en mouvement
    uint8_t activity =
        0; ///< 0 inconnu, 1 véhicule, 2 vélo, 3 à pied, 4 immobile, 5 penché, 6 marche, 7 course
    uint16_t steps = 0; ///< Nombre de pas depuis le démarrage.
};

/// @brief Ce qu'un détecteur vient de signaler.
struct ImuEvent {
    uint8_t id = 0;     ///< Numéro du rapport SH-2 (Bno08x::TAP, Bno08x::SHAKE...).
    uint16_t value = 0; ///< Détail, propre à chaque détecteur. Voir describe().
};

/**
 * @brief Cherche une fonction d'après son nom, celui utilisé dans robot.yaml.
 * @param name nom : « tap », « shake »...
 * @param[out] out réglages de la fonction ; inchangé si le nom est inconnu.
 * @return faux si le nom est inconnu.
 */
bool imuFeature(const std::string &name, ImuFeature &out);
/**
 * @brief Nom d'une fonction d'après son numéro.
 * @param id numéro du rapport SH-2.
 * @return le nom, « ? » si inconnu.
 */
const char *imuFeatureName(uint8_t id);
/**
 * @brief Décrit un événement en clair.
 * @param event événement donné par Bno08x::take().
 * @return une phrase courte, par exemple « secoué X ».
 */
std::string describe(const ImuEvent &event);

/// @brief Compteurs, pour juger la qualité de la liaison.
struct ImuStats {
    uint32_t packets = 0;         ///< Paquets reçus.
    uint32_t lost_reports = 0;    ///< Orientations manquantes, d'après leur numéro de séquence.
    uint32_t bad_reports = 0;     ///< Quaternions refusés car faux.
    uint32_t unknown_reports = 0; ///< Rapports inconnus ou coupés : le reste du paquet est perdu.
    uint32_t bus_errors = 0;      ///< Lectures I2C ratées.
    uint32_t resets = 0;          ///< Redémarrages imprévus du capteur.
};

/**
 * @brief Convertit un quaternion en angles, en radians, ordre Z-Y-X (convention ROS).
 * @param w partie réelle du quaternion, supposé normalisé.
 * @param x composante x.
 * @param y composante y.
 * @param z composante z.
 * @param[out] roll roulis.
 * @param[out] pitch tangage.
 * @param[out] yaw cap.
 */
void quaternionToEuler(double w, double x, double y, double z, double &roll, double &pitch,
                       double &yaw);

/**
 * @brief Driver du BNO08x : l'orientation, plus les fonctions choisies.
 *
 * @code
 * Bno08x imu;
 * if (!imu.begin("/dev/i2c-1", 0x4A)) { ... imu.error() ... }
 * while (imu.poll()) {            // quelques millisecondes entre deux appels
 *     Orientation o;
 *     if (imu.take(o)) { ... }    // vrai une fois par nouvelle mesure
 * }
 * @endcode
 *
 * **Le protocole.** La puce parle par paquets (SHTP). Chacun commence par 4 octets : longueur sur 2
 * octets, canal, numéro de séquence. Les canaux utilisés : 1 = redémarrage, 2 = réglages, 3 =
 * mesures, 4 = mesures « réveil ». Un paquet de mesures contient plusieurs rapports collés, chacun
 * d'une longueur connue d'avance selon son numéro (SH-2).
 *
 * @warning Presque toutes les fonctions peuvent attendre le capteur : à utiliser depuis un seul
 * thread, dédié.
 *
 * Les fonctions `bus...()` sont virtuelles : les tests les remplacent par un capteur simulé.
 *
 * @see doc/IMU_BNO08X.md pour le protocole, doc/FONCTIONS_IMU.md pour les détecteurs.
 */
class Bno08x {
  public:
    static constexpr uint8_t ROTATION_VECTOR =
        0x05; ///< Orientation avec magnétomètre : cap absolu.
    static constexpr uint8_t GAME_ROTATION_VECTOR = 0x08; ///< Sans magnétomètre : cap relatif.
    static constexpr uint8_t GYROSCOPE = 0x02;            ///< Vitesse de rotation.
    static constexpr uint8_t LINEAR_ACCELERATION = 0x04;  ///< Accélération sans la gravité.
    static constexpr uint8_t TAP = 0x10;                  ///< Tape, simple ou double.
    static constexpr uint8_t STEP_COUNTER = 0x11;         ///< Nombre de pas.
    static constexpr uint8_t SIGNIFICANT_MOTION = 0x12; ///< Déplacement important, une seule fois.
    static constexpr uint8_t STABILITY_CLASSIFIER = 0x13; ///< Posé, stable, en mouvement.
    static constexpr uint8_t SHAKE = 0x19;                ///< Secousse.
    static constexpr uint8_t FLIP = 0x1A;                 ///< Retournement.
    static constexpr uint8_t PICKUP = 0x1B; ///< Prise en main, pensée pour un téléphone.
    static constexpr uint8_t STABILITY_DETECTOR = 0x1C; ///< Commence à bouger ou devient stable.
    static constexpr uint8_t ACTIVITY = 0x1E;           ///< Marche, vélo, véhicule...
    static constexpr uint8_t SLEEP = 0x1F;              ///< Sommeil.
    static constexpr uint8_t TILT = 0x20;               ///< Changement d'inclinaison.
    static constexpr uint8_t POCKET = 0x21;             ///< Mis dans une poche.
    static constexpr uint8_t CIRCLE = 0x22;             ///< Geste en cercle.

    /// Ne touche pas au matériel : c'est begin() qui ouvre le bus.
    Bno08x() = default;
    /// Ferme le bus.
    virtual ~Bno08x();
    /// Copie interdite : un seul objet possède le matériel.
    Bno08x(const Bno08x &) = delete;
    /// Copie interdite.
    Bno08x &operator=(const Bno08x &) = delete;

    /**
     * @brief Choisit les fonctions à activer en plus de l'orientation. À appeler avant begin().
     * @param features liste, voir imuFeature().
     */
    void setFeatures(std::vector<ImuFeature> features) { features_ = std::move(features); }
    /// @brief Fonctions choisies avec setFeatures(). @return la liste, dans le même ordre.
    const std::vector<ImuFeature> &features() const { return features_; }

    /**
     * @brief Ouvre le bus, redémarre le capteur, active l'orientation et attend la première mesure.
     *
     * Dure 3 s au plus. Les autres fonctions sont activées ensuite, au fil des appels à poll().
     *
     * @param device bus I2C, par exemple `/dev/i2c-1`.
     * @param address adresse du capteur : 0x4A ou 0x4B.
     * @param report #ROTATION_VECTOR ou #GAME_ROTATION_VECTOR.
     * @param interval_us temps entre deux mesures, en µs (20000 = 50 Hz).
     * @return faux en cas d'échec ; la raison est dans error().
     */
    bool begin(const std::string &device, int address, uint8_t report = ROTATION_VECTOR,
               uint32_t interval_us = 20000);
    /// @brief Ferme le bus et oublie tout l'état. Sans effet si rien n'est ouvert.
    void end();

    /**
     * @brief Lit tout ce qui est disponible. À appeler souvent (toutes les 5 ms ici).
     *
     * S'occupe aussi des activations en attente, y compris après un redémarrage imprévu du capteur.
     *
     * @return faux si le bus est en erreur depuis plus de 0,5 s : il faut refaire begin(). Une
     * erreur isolée est normale et ne compte pas.
     */
    bool poll();
    /**
     * @brief Donne la dernière orientation, une seule fois par nouvelle mesure.
     * @param[out] out la mesure ; inchangé s'il n'y a rien de nouveau.
     * @return vrai s'il y avait une nouvelle mesure.
     */
    bool take(Orientation &out);
    /**
     * @brief Donne le plus ancien événement en attente. À appeler jusqu'à obtenir faux.
     * @param[out] out l'événement ; inchangé s'il n'y en a pas.
     * @return vrai s'il y avait un événement.
     */
    bool take(ImuEvent &out);
    /// @brief Rotation, accélération et états. @return les dernières valeurs reçues.
    const ImuMotion &motion() const { return motion_; }
    /**
     * @brief Le capteur a-t-il confirmé que cette fonction est active ?
     * @param id numéro du rapport SH-2.
     * @return vrai s'il l'a confirmé. Compter 1 à 2 s après begin() pour avoir toutes les réponses.
     */
    bool confirmed(uint8_t id) const { return confirmed_.count(id) != 0; }

    /**
     * @brief Enregistre la calibration dans le capteur, qui la garde sans alimentation.
     * @return vrai si le capteur a confirmé ; attend sa réponse 1 s au plus.
     */
    bool saveCalibration();
    /**
     * @brief Le cap actuel devient zéro, jusqu'au prochain redémarrage du capteur.
     *
     * Jette les mesures pendant 0,1 s, puis change Orientation::yaw_reference.
     *
     * @return vrai si la demande est partie. Le capteur ne confirme pas cette commande.
     */
    bool zeroYaw();

    /**
     * @brief Temps écoulé depuis la dernière orientation (ou depuis begin()).
     * @return une durée en secondes ; si elle grandit, le capteur est muet.
     */
    double secondsSinceMeasure() const;

    /// @brief Compteurs de la liaison, cumulés depuis la création. @return les compteurs.
    const ImuStats &stats() const { return stats_; }
    /// @brief Explication du dernier échec. @return un texte en français, vide si tout va bien.
    const std::string &error() const { return error_; }

  protected:
    /** @name Accès au bus
     *  Remplacés par un capteur simulé dans les tests.
     *  @{ */
    /**
     * @brief Ouvre le bus I2C.
     * @param device fichier du bus.
     * @param address adresse du capteur.
     * @return faux en cas d'échec, avec la raison dans `errno`.
     */
    virtual bool busOpen(const std::string &device, int address);
    /// @brief Ferme le bus. Sans effet s'il n'est pas ouvert.
    virtual void busClose();
    /**
     * @brief Lit des octets.
     * @param[out] data destination, d'au moins `n` octets.
     * @param n nombre d'octets.
     * @return vrai si les `n` octets ont été lus.
     */
    virtual bool busRead(uint8_t *data, size_t n);
    /**
     * @brief Écrit des octets en une seule transaction.
     * @param data octets à envoyer.
     * @param n nombre d'octets.
     * @return vrai si tout est parti ; faux si le capteur, occupé, a refusé.
     */
    virtual bool busWrite(const uint8_t *data, size_t n);
    /** @} */

  private:
    /// @brief Un paquet SHTP reçu.
    struct Packet {
        uint8_t channel = 0;          ///< Canal, de 0 à 5.
        std::vector<uint8_t> payload; ///< Contenu, sans l'en-tête de 4 octets.
    };
    /// @brief Résultat d'une lecture.
    enum class Read {
        Packet,  ///< Un paquet a été lu.
        Nothing, ///< Le capteur n'a rien à dire.
        Error    ///< Lecture ratée ou incohérente.
    };

    /**
     * @brief Note l'erreur et ferme tout.
     * @param message explication, relue par error().
     * @return toujours faux, pour écrire `return fail("...")`.
     */
    bool fail(const std::string &message);
    /**
     * @brief Envoie un paquet, en réessayant 5 fois si le capteur est occupé.
     * @param channel canal SHTP.
     * @param payload contenu, sans l'en-tête.
     * @param n taille du contenu, 124 octets au plus.
     * @return vrai si le paquet est parti.
     */
    bool send(uint8_t channel, const uint8_t *payload, size_t n);
    /**
     * @brief Lit un paquet : d'abord l'en-tête pour connaître la longueur, puis le tout.
     * @param[out] p le paquet, rempli seulement si le résultat est Read::Packet.
     * @return ce qui s'est passé.
     */
    Read receive(Packet &p);
    /**
     * @brief Envoie la demande d'activation d'une fonction (Set Feature, 17 octets).
     * @param feature fonction et réglages.
     * @return vrai si la demande est partie.
     */
    bool enable(const ImuFeature &feature);
    /// @brief Met en attente l'activation, puis la vérification, de toutes les fonctions choisies.
    void queueFeatures();
    /// @brief Envoie une seule des demandes en attente.
    void sendPending();
    /**
     * @brief Envoie une commande (rapport 0xF2, 12 octets).
     * @param id numéro de la commande.
     * @param p0 1er paramètre.
     * @param p1 2e paramètre.
     * @param p2 3e paramètre.
     * @return vrai si elle est partie ; faux si le capteur n'est pas démarré.
     */
    bool command(uint8_t id, uint8_t p0 = 0, uint8_t p1 = 0, uint8_t p2 = 0);
    /**
     * @brief Traite les paquets reçus jusqu'à ce qu'une condition soit vraie.
     *
     * Tolère les erreurs de lecture : le capteur ne répond plus du tout pendant son redémarrage.
     *
     * @tparam Done fonction sans argument qui retourne un booléen.
     * @param timeout_ms attente maximale.
     * @param done la condition.
     * @return faux si le délai est dépassé.
     */
    template <typename Done> bool waitFor(int timeout_ms, Done done);
    /**
     * @brief Aiguille un paquet selon son canal et repère les redémarrages.
     * @param p paquet reçu.
     */
    void handle(const Packet &p);
    /**
     * @brief Découpe un paquet de mesures (canaux 3 et 4) en rapports.
     * @param data contenu du paquet.
     */
    void parseReports(const std::vector<uint8_t> &data);
    /**
     * @brief Lit une réponse du canal 2 : fonction confirmée ou résultat d'une commande.
     * @param data contenu du paquet.
     */
    void parseControl(const std::vector<uint8_t> &data);
    /**
     * @brief Décode tout rapport autre que l'orientation : met à jour motion_ ou events_.
     * @param r début du rapport, de longueur déjà vérifiée.
     */
    void onFeature(const uint8_t *r);
    /**
     * @brief Décode une orientation et refuse les quaternions faux.
     * @param r début du rapport, de longueur déjà vérifiée.
     * @param reference heure de référence du paquet, en centaines de µs avant la réception.
     */
    void onQuaternion(const uint8_t *r, int64_t reference);

    int fd_ = -1;                      ///< Descripteur du bus, -1 = fermé.
    uint8_t report_ = ROTATION_VECTOR; ///< Rapport d'orientation choisi.
    uint32_t interval_us_ = 20000;     ///< Temps entre deux orientations.
    uint8_t seq_out_[8] = {};          ///< Prochain numéro de séquence à envoyer, par canal.
    uint8_t last_report_seq_ = 0;      ///< Numéro de la dernière orientation reçue.
    bool report_seq_ok_ = false;       ///< last_report_seq_ est valable.
    bool running_ = false;             ///< begin() a réussi.
    bool reset_done_ = false;          ///< Le capteur a annoncé la fin de son redémarrage.
    uint8_t yaw_reference_ = 0;        ///< Voir Orientation::yaw_reference.
    bool fresh_ = false;               ///< Une orientation attend take().
    int errors_in_a_row_ = 0;          ///< Lectures ratées de suite.
    std::chrono::steady_clock::time_point first_error_{};  ///< Début de cette série d'erreurs.
    std::chrono::steady_clock::time_point last_measure_{}; ///< Dernière orientation reçue.
    Orientation orientation_;                              ///< Dernière orientation.
    ImuMotion motion_;                                     ///< Dernières valeurs de mouvement.
    std::deque<ImuEvent> events_;      ///< Événements en attente de take(), 32 au plus.
    std::vector<ImuFeature> features_; ///< Fonctions choisies.
    std::deque<ImuFeature> to_enable_; ///< À activer, une par poll().
    std::deque<uint8_t> to_confirm_;   ///< À vérifier auprès du capteur.
    std::set<uint8_t> confirmed_;      ///< Fonctions que le capteur dit actives.
    uint8_t command_seq_ = 0;          ///< Numéro de la dernière commande.
    int command_status_ = -1;          ///< Réponse, 0 = succès, -1 = pas encore de réponse
    ImuStats stats_;                   ///< Compteurs.
    std::string error_;                ///< Dernière erreur.
    std::vector<uint8_t> buffer_;      ///< Zone de réception, gardée pour ne pas réallouer.
};

} // namespace robot::driver

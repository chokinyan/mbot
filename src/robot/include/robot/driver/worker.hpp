/**
 * @file worker.hpp
 * @brief Thread d'un appareil : connexion, lecture, reconnexion.
 */
#pragma once

#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace robot::driver {

/**
 * @brief Ce qu'il faut savoir faire d'un appareil. Tout est appelé depuis le thread du Worker.
 *
 * Seuls `open` et `step` sont obligatoires.
 */
struct Device {
    std::function<bool()> open;  ///< Ouvre l'appareil. Faux = absent, on réessaiera.
    std::function<bool()> step;  ///< Un tour de lecture, court. Faux = appareil perdu.
    std::function<void()> close; ///< Ferme l'appareil. Appelée après chaque open(), même raté.
    std::function<void()>
        idle; ///< Appelée toutes les 100 ms pendant l'attente avant un nouvel essai.
    /// Une exception a eu lieu. Reçoit son texte. L'appareil est ensuite fermé puis rouvert.
    std::function<void(const std::string &)> crashed;
};

/**
 * @brief Fait vivre un appareil dans son propre thread et le reconnecte tout seul.
 *
 * @code
 * open() --vrai--> step() step() step() --faux--> close() --> open() ...
 *   \--faux--> close() --> attente --> open() ...
 * @endcode
 *
 * Une exception ne tue ni le thread ni le programme : elle compte comme une panne de l'appareil.
 *
 * @warning À déclarer en dernier dans une classe : il est alors détruit en premier, donc le thread
 * est fini avant que ce qu'il utilise ne disparaisse.
 */
class Worker {
  public:
    Worker() = default;
    /// Arrête le thread et attend sa fin.
    ~Worker();
    /// Copie interdite : un thread n'a qu'un propriétaire.
    Worker(const Worker &) = delete;
    /// Copie interdite.
    Worker &operator=(const Worker &) = delete;

    /**
     * @brief Lance le thread. À appeler une seule fois.
     * @param device fonctions de l'appareil.
     * @param retry attente avant de réessayer un appareil absent.
     */
    void start(Device device, std::chrono::milliseconds retry = std::chrono::seconds(2));
    /// @brief Demande l'arrêt et attend la fin du thread. Sans effet s'il ne tourne pas.
    void stop();
    /// @brief L'arrêt est-il demandé ? @return vrai si oui.
    bool stopping() const;
    /**
     * @brief Attend, mais se réveille tout de suite si l'arrêt est demandé.
     * @param duration durée.
     * @return faux si l'arrêt est demandé.
     */
    bool sleep(std::chrono::milliseconds duration);

  private:
    /**
     * @brief Boucle du thread.
     * @param device fonctions de l'appareil.
     * @param retry attente avant de réessayer.
     */
    void run(const Device &device, std::chrono::milliseconds retry);

    mutable std::mutex mutex_;     ///< Protège stop_.
    std::condition_variable wake_; ///< Réveille sleep() à l'arrêt.
    bool stop_ = false;            ///< Arrêt demandé.
    std::thread thread_;           ///< Le thread.
};

} // namespace robot::driver

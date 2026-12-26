/**
 * @file latest.hpp
 * @brief Dernière valeur reçue, avec son âge.
 */
#pragma once

#include <chrono>
#include <utility>

namespace robot {

/**
 * @brief Garde la dernière valeur reçue et sait si elle est encore valable.
 *
 * Partout dans le rover, une information trop vieille ne doit plus compter : ordre, capteur,
 * encodeur. Cette classe évite de réécrire ce calcul, et l'oubli du cas « jamais reçu ».
 *
 * @tparam T type de la valeur.
 */
template <typename T> class Latest {
  public:
    using Clock = std::chrono::steady_clock; ///< Horloge qui n'est jamais remise à l'heure.

    /**
     * @brief Remplace la valeur.
     * @param value nouvelle valeur.
     * @param now instant de réception.
     */
    void set(T value, Clock::time_point now = Clock::now()) {
        value_ = std::move(value);
        time_ = now;
        received_ = true;
    }

    /**
     * @brief La valeur est-elle récente ?
     * @param now instant présent.
     * @param lifetime durée de vie d'une valeur.
     * @return faux si elle est trop vieille ou si rien n'a jamais été reçu.
     */
    bool fresh(Clock::time_point now, Clock::duration lifetime) const {
        return received_ && now - time_ < lifetime;
    }

    /// @brief Dernière valeur, même périmée. @return la valeur par défaut si rien n'a été reçu.
    const T &value() const { return value_; }

  private:
    T value_{};                ///< Dernière valeur.
    Clock::time_point time_{}; ///< Son arrivée.
    bool received_ = false;    ///< Au moins une valeur est arrivée.
};

} // namespace robot

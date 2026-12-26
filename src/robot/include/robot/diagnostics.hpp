/**
 * @file diagnostics.hpp
 * @brief Raccourcis pour remplir un `diagnostic_msgs/DiagnosticArray`, l'état standard de ROS.
 */
#pragma once

#include <initializer_list>
#include <sstream>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>

namespace robot {

/// @brief Une ligne « clé = valeur » d'un état.
struct Detail {
    std::string key;   ///< Nom.
    std::string value; ///< Valeur, toujours du texte dans ce type de message.

    /// @brief Construit la ligne. @param k nom. @param v valeur : nombre, texte ou booléen.
    template <typename T> Detail(const std::string &k, const T &v) : key(k) {
        std::ostringstream text;
        text << std::boolalpha << v;
        value = text.str();
    }
};

/**
 * @brief Fabrique l'état d'un élément du rover.
 * @param name nom de l'élément, par exemple `imu`.
 * @param level `DiagnosticStatus::OK`, `WARN`, `ERROR` ou `STALE` (ne répond plus).
 * @param message résumé en clair.
 * @param details valeurs à montrer.
 * @return l'état, à ajouter dans `DiagnosticArray::status`.
 */
inline diagnostic_msgs::msg::DiagnosticStatus status(const std::string &name, unsigned char level,
                                                     const std::string &message,
                                                     std::initializer_list<Detail> details = {}) {
    diagnostic_msgs::msg::DiagnosticStatus out;
    out.name = name;
    out.level = level;
    out.message = message;
    for (const auto &detail : details) {
        diagnostic_msgs::msg::KeyValue line;
        line.key = detail.key;
        line.value = detail.value;
        out.values.push_back(line);
    }
    return out;
}

/// @brief État d'un appareil. @param name nom. @param ok répond. @param details valeurs.
/// @return OK, ou STALE s'il ne répond plus.
inline diagnostic_msgs::msg::DiagnosticStatus device(const std::string &name, bool ok,
                                                     std::initializer_list<Detail> details = {}) {
    using diagnostic_msgs::msg::DiagnosticStatus;
    return status(name, ok ? DiagnosticStatus::OK : DiagnosticStatus::STALE,
                  ok ? "ok" : "absent", details);
}

} // namespace robot

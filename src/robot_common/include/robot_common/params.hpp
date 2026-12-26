/**
 * @file params.hpp
 * @brief Lecture vérifiée des réglages (fichiers .yaml).
 */
#pragma once

#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>

/// @brief Outils communs à tous nos paquets.
namespace robot_common {

/// @brief Réglage inutilisable. Le message dit lequel et pourquoi.
class ConfigError : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

/**
 * @brief Lit un réglage : texte, booléen ou liste. Pour un nombre, voir number() et integer().
 *
 * Les réglages sont lus une seule fois, au démarrage. Ils sont donc déclarés en lecture seule :
 * sans cela, `ros2 param set` répondrait « réussi » sans rien changer.
 *
 * @tparam T type du réglage.
 * @param node nœud propriétaire.
 * @param name nom du réglage.
 * @param fallback valeur si le fichier ne le donne pas.
 * @param description texte affiché par `ros2 param describe`.
 * @return la valeur.
 * @throws ConfigError si la valeur n'est pas du bon type.
 */
template <typename T>
T setting(rclcpp::Node &node, const std::string &name, const T &fallback,
          const std::string &description) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    try {
        return node.declare_parameter<T>(name, fallback, descriptor);
    } catch (const rclcpp::exceptions::InvalidParameterTypeException &) {
        throw ConfigError(std::string(node.get_name()) + " : « " + name +
                          " » n'a pas le bon type (" + description + ")");
    }
}

/**
 * @brief Lit un nombre et vérifie ses limites. Accepte `45` comme `45.0`.
 *
 * ROS seul refuserait l'entier, ce qui arrêterait le programme pour un « .0 » oublié.
 *
 * @param node nœud propriétaire.
 * @param name nom du réglage.
 * @param fallback valeur si le fichier ne le donne pas.
 * @param min plus petite valeur permise.
 * @param max plus grande valeur permise.
 * @param description texte affiché par `ros2 param describe`.
 * @return la valeur.
 * @throws ConfigError si ce n'est pas un nombre ou s'il est hors limites.
 */
inline double number(rclcpp::Node &node, const std::string &name, double fallback, double min,
                     double max, const std::string &description) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    descriptor.dynamic_typing = true; // sinon ROS refuse un entier
    const auto value = node.declare_parameter(name, rclcpp::ParameterValue(fallback), descriptor);
    double out = std::numeric_limits<double>::quiet_NaN();
    if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        out = value.get<double>();
    else if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        out = static_cast<double>(value.get<int64_t>());
    if (!(out >= min && out <= max)) { // écrit ainsi pour refuser aussi NaN
        std::ostringstream text;       // to_string() écrirait « 2.000000 »
        text << node.get_name() << " : « " << name << " » doit être un nombre entre " << min
             << " et " << max << " (" << description << ")";
        throw ConfigError(text.str());
    }
    return out;
}

/**
 * @brief Lit un nombre entier et vérifie ses limites.
 * @param node nœud propriétaire.
 * @param name nom du réglage.
 * @param fallback valeur si le fichier ne le donne pas.
 * @param min plus petite valeur permise.
 * @param max plus grande valeur permise.
 * @param description texte affiché par `ros2 param describe`.
 * @return la valeur.
 * @throws ConfigError si ce n'est pas un entier ou s'il est hors limites.
 */
inline int integer(rclcpp::Node &node, const std::string &name, int fallback, int min, int max,
                   const std::string &description) {
    const auto value = setting<int64_t>(node, name, fallback, description);
    if (value < min || value > max)
        throw ConfigError(std::string(node.get_name()) + " : « " + name + " » doit être entre " +
                          std::to_string(min) + " et " + std::to_string(max) + " (" + description +
                          ")");
    return static_cast<int>(value);
}

/**
 * @brief Signale les réglages du fichier que le nœud ne connaît pas : le plus souvent, une faute de
 * frappe. À appeler une fois tous les réglages lus.
 * @param node nœud à vérifier.
 * @return le nombre de réglages inconnus.
 */
inline int warnUnknown(rclcpp::Node &node) {
    int unknown = 0;
    for (const auto &[name, value] :
         node.get_node_parameters_interface()->get_parameter_overrides()) {
        if (node.has_parameter(name) || name.rfind("qos_overrides.", 0) == 0)
            continue;
        RCLCPP_ERROR(node.get_logger(), "Réglage inconnu, ignoré : « %s » (faute de frappe ?)",
                     name.c_str());
        ++unknown;
    }
    return unknown;
}

} // namespace robot_common

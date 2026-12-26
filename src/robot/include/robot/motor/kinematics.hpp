/**
 * @file kinematics.hpp
 * @brief Géométrie du rover V3 et calcul des roues. Fonctions pures, sans ROS.
 *
 * Repère : x vers l'avant, y vers la gauche, origine au centre du rover.
 * Angles en degrés, + = gauche. Vitesses en m/s, + = avancer.
 */
#pragma once

#include <array>
#include <string>

/// @brief Tout ce qui fait rouler le rover : calcul des roues et échanges avec le Mega.
namespace robot::motor {

inline constexpr int WHEEL_COUNT = 6;         ///< Nombre de roues.
inline constexpr double MAX_STEER_DEG = 30.0; ///< Braquage maximal d'une roue, en degrés.
inline constexpr double MIN_TURN_RADIUS_M =
    0.5165; ///< Rayon de virage minimal : 30° à la roue intérieure.
inline constexpr double WHEEL_OFFSET_M =
    0.058; ///< Distance du pivot de direction au plan de la roue

/**
 * @brief Une roue et sa place sur le rover.
 *
 * x et y donnent le pivot de direction, ou la roue elle-même si elle ne pivote pas.
 */
struct Wheel {
    int id;           ///< Identifiant du diagramme ROS = numéro de moteur M1 à M6.
    const char *name; ///< Abréviation, utilisée dans les JointState : F/M/B puis L/R.
    double x;         ///< Position vers l'avant, en m.
    double y;         ///< Position vers la gauche, en m.
    bool steerable;   ///< A un servo de direction.
};

/// Les 6 roues, rangées par identifiant : la roue `id` est `WHEELS[id - 1]`.
inline constexpr std::array<Wheel, WHEEL_COUNT> WHEELS{{
    {1, "FR", 0.200, -0.170, true},
    {2, "MR", 0.0, -0.228, false},
    {3, "BR", -0.200, -0.170, true},
    {4, "FL", 0.200, 0.170, true},
    {5, "ML", 0.0, 0.228, false},
    {6, "BL", -0.200, 0.170, true},
}};

/// Rayon d'une roue (diamètre 100 mm) : vitesse au sol = vitesse de rotation x rayon.
inline constexpr double WHEEL_RADIUS_M = 0.05;

/// @brief Retrouve une roue. @param name son nom, par exemple « FL ».
/// @return son identifiant, 1 à 6 ; 0 si le nom est inconnu.
inline int wheelId(const std::string &name) {
    for (const Wheel &wheel : WHEELS)
        if (name == wheel.name)
            return wheel.id;
    return 0;
}

/// @brief Ordre de déplacement du rover entier.
struct Drive {
    double v = 0;     ///< Vitesse, en m/s, + = avancer.
    double omega = 0; ///< Vitesse de rotation, en rad/s, + = tourner à gauche.
};

/// @brief Consigne de chaque roue, case `id - 1`.
struct WheelTargets {
    std::array<double, WHEEL_COUNT> speed{};     ///< Vitesse au sol, en m/s.
    std::array<double, WHEEL_COUNT> angle_deg{}; ///< Angle de la roue, en degrés.
};

/**
 * @brief Ramène l'ordre à ce que le rover sait faire.
 *
 * Limite la vitesse en gardant le même virage, puis la rotation pour respecter #MIN_TURN_RADIUS_M
 * (omega = v / rayon). Le rover ne peut pas tourner sur place : si v = 0, omega devient 0.
 *
 * @param drive ordre demandé.
 * @param max_speed vitesse maximale, en m/s, positive.
 * @return l'ordre réalisable ; un arrêt si `drive` contient une valeur invalide (NaN, infini).
 */
Drive limit(const Drive &drive, double max_speed);

/**
 * @brief Calcule la vitesse et l'angle de chaque roue.
 *
 * Chaque roue doit suivre un cercle autour du même point. En un point (x, y) du rover, la vitesse
 * du sol vaut `(v - omega * y, omega * x)` : la roue s'oriente dans cette direction et tourne à
 * cette vitesse, corrigée du décalage entre le pivot et la roue (#WHEEL_OFFSET_M).
 *
 * @param drive ordre déjà passé par limit().
 * @return les consignes des 6 roues ; angle nul pour les roues du milieu.
 */
WheelTargets wheelTargets(const Drive &drive);

} // namespace robot::motor

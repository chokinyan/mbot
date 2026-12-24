#pragma once

#include <array>

// Géométrie du rover V3 et calcul des roues. Fonctions pures, sans ROS.
// Repère : x avant, y gauche. Angles en degrés, + = gauche. Vitesses en m/s, + = avancer.
namespace robot::motor {

inline constexpr int WHEEL_COUNT = 6;
inline constexpr double MAX_STEER_DEG = 30.0;
inline constexpr double MIN_TURN_RADIUS_M = 0.5165; // braquage de 30° à la roue intérieure
inline constexpr double WHEEL_OFFSET_M = 0.058;     // du pivot de direction au plan de la roue

struct Wheel {
    int id; // identifiant du diagramme ROS = numéro de moteur M1 à M6
    const char *name;
    double x, y; // pivot de direction, ou la roue elle-même si elle ne pivote pas
    bool steerable;
};

// Rangées par ID : WHEELS[id - 1]
inline constexpr std::array<Wheel, WHEEL_COUNT> WHEELS{{
    {1, "avant droite", 0.200, -0.170, true},
    {2, "milieu droite", 0.0, -0.228, false},
    {3, "arrière droite", -0.200, -0.170, true},
    {4, "avant gauche", 0.200, 0.170, true},
    {5, "milieu gauche", 0.0, 0.228, false},
    {6, "arrière gauche", -0.200, 0.170, true},
}};

struct Drive {
    double v = 0, omega = 0; // m/s, rad/s
};

struct WheelTargets {
    std::array<double, WHEEL_COUNT> speed{}, angle_deg{};
};

// Ramène l'ordre à ce que le rover sait faire (vitesse, rayon de virage).
// Il ne peut pas tourner sur place : si v = 0, omega devient 0. Ordre invalide (NaN) = arrêt.
Drive limit(const Drive &drive, double max_speed);

// Vitesse et angle de chaque roue pour un ordre déjà limité.
WheelTargets wheelTargets(const Drive &drive);

} // namespace robot::motor

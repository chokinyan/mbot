/**
 * @file timing.hpp
 * @brief Tous les délais entre nœuds, au même endroit.
 *
 * Ils dépendent les uns des autres : chaque valeur doit être renvoyée plusieurs fois avant
 * d'expirer. Les `static_assert` empêchent de compiler si un changement casse cette règle.
 */
#pragma once

#include <chrono>

/// @brief Délais entre nœuds. Ceux de la liaison avec le Mega sont dans robot::driver::MegaLink.
namespace robot::timing {

using std::chrono::milliseconds;

/// Rythme de sensor, main, motor et encoder.
inline constexpr milliseconds PERIOD{50};
/// Un ordre ou un résumé plus vieux ne compte plus : le rover s'arrête.
inline constexpr milliseconds ORDER_LIFETIME{500};
/// Sans état des roues depuis plus longtemps, le Mega est annoncé absent.
inline constexpr milliseconds WHEELS_LIFETIME{250};
/// Un capteur silencieux depuis plus longtemps est considéré absent.
inline constexpr milliseconds SENSOR_LIFETIME{1000};
/// Un appareil ouvert mais muet depuis plus longtemps est rouvert.
inline constexpr milliseconds DEVICE_SILENCE{2000};

static_assert(ORDER_LIFETIME >= 4 * PERIOD, "un ordre doit survivre à quelques messages perdus");
static_assert(WHEELS_LIFETIME >= 4 * PERIOD, "le Mega paraîtrait absent");
// Les ultrasons sont les capteurs les plus lents : 3 capteurs, 60 ms chacun
static_assert(SENSOR_LIFETIME >= milliseconds(4 * 3 * 60), "un ultrason paraîtrait absent");

} // namespace robot::timing

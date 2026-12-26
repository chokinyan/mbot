/**
 * @file usb_ports.hpp
 * @brief Recherche du port série du lidar.
 */
#pragma once

#include <string>
#include <vector>

namespace robot::driver {

/**
 * @brief Ports USB où le lidar peut être branché, le plus probable en premier.
 *
 * Le nom (`/dev/ttyUSB0`, `ttyUSB1`, `ttyACM0`...) dépend de l'ordre de branchement. L'identifiant
 * de la puce USB, lui, ne change pas : la carte du X4 a une puce CP210x (10c4:ea60).
 *
 * Les Arduino et leurs copies (puce CH340) sont écartés : ouvrir leur port les redémarre. Un lidar
 * branché par une telle puce doit donc avoir son port écrit dans robot.yaml.
 *
 * @param sys dossier du noyau, remplacé dans les tests.
 * @return des chemins comme `/dev/ttyUSB0` ; vide si aucun ne convient.
 */
std::vector<std::string> lidarPorts(const std::string &sys = "/sys/class/tty");

} // namespace robot::driver

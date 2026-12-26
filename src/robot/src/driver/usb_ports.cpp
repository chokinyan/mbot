/**
 * @file usb_ports.cpp
 * @brief Recherche du port série du lidar.
 */
#include "robot/driver/usb_ports.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>

namespace fs = std::filesystem;

namespace robot::driver {

namespace {

/**
 * @brief Identifiant de l'appareil USB auquel appartient un port.
 * @param tty dossier du port, par exemple `/sys/class/tty/ttyUSB0`.
 * @return `fabricant:produit`, par exemple `10c4:ea60` ; vide si ce n'est pas un port USB.
 */
std::string usbId(const fs::path &tty) {
    std::error_code error;
    // Le lien mène au port ; l'appareil USB est l'un des dossiers au-dessus
    for (fs::path dir = fs::canonical(tty / "device", error); !error && dir.has_relative_path();
         dir = dir.parent_path()) {
        std::string vendor, product;
        std::ifstream(dir / "idVendor") >> vendor;
        std::ifstream(dir / "idProduct") >> product;
        if (!vendor.empty())
            return vendor + ":" + product;
    }
    return "";
}

} // namespace

std::vector<std::string> lidarPorts(const std::string &sys) {
    std::vector<std::string> likely, others;
    std::error_code error;
    for (fs::directory_iterator it(sys, error), end; !error && it != end; it.increment(error)) {
        const std::string name = it->path().filename().string();
        if (name.rfind("ttyUSB", 0) != 0 && name.rfind("ttyACM", 0) != 0)
            continue;
        const std::string id = usbId(it->path());
        const std::string vendor = id.substr(0, 4);
        if (id == "10c4:ea60")
            likely.push_back("/dev/" + name);
        else if (vendor != "2341" && vendor != "2a03" && vendor != "1a86") // Arduino et copies
            others.push_back("/dev/" + name);
    }
    std::sort(likely.begin(), likely.end());
    std::sort(others.begin(), others.end());
    likely.insert(likely.end(), others.begin(), others.end());
    return likely;
}

} // namespace robot::driver

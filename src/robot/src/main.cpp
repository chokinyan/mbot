/**
 * @file main.cpp
 * @brief Point d'entrée : crée tous les nœuds et les fait tourner ensemble.
 */
#include "robot/debug.hpp"
#include "robot/motor/angular.hpp"
#include "robot/motor/encoder.hpp"
#include "robot/motor/motor.hpp"
#include "robot/motor/speed.hpp"
#include "robot/rover.hpp"
#include "robot/sensor/imu.hpp"
#include "robot/sensor/lidar.hpp"
#include "robot/sensor/sensor.hpp"
#include "robot/sensor/ultrason.hpp"

#include <cstdlib>

#include <rclcpp/rclcpp.hpp>
#include <robot_common/params.hpp>

namespace {

/// Code de sortie d'un réglage faux : relancer le programme n'y changerait rien (voir
/// scripts/service_pi.sh).
constexpr int EXIT_CONFIG = 2;

/// @brief Crée tous les nœuds et les fait tourner. Ne revient qu'à l'arrêt du programme.
void run() {
    // motor crée la liaison avec le Mega, les trois autres la partagent
    const auto motor = std::make_shared<robot::motor::MotorNode>();
    const std::vector<rclcpp::Node::SharedPtr> nodes = {
        std::make_shared<robot::RoverNode>(),
        std::make_shared<robot::DebugNode>(),
        std::make_shared<robot::sensor::SensorNode>(),
        std::make_shared<robot::sensor::ImuNode>(),
        std::make_shared<robot::sensor::ImuNode>( // 2e IMU, active si enabled: true
            rclcpp::NodeOptions(), std::make_unique<robot::driver::Bno08x>(), robot::IMU2_TOPIC),
        std::make_shared<robot::sensor::LidarNode>(),
        std::make_shared<robot::sensor::UltrasonNode>(),
        motor,
        std::make_shared<robot::motor::SpeedNode>(motor->link()),
        std::make_shared<robot::motor::AngularNode>(motor->link()),
        std::make_shared<robot::motor::EncoderNode>(motor->link()),
    };

    rclcpp::executors::SingleThreadedExecutor executor;
    for (const auto &node : nodes)
        executor.add_node(node);
    executor.spin();
} // les nœuds s'arrêtent ici : moteurs et lidar coupés, même après une exception

} // namespace

/**
 * @brief Lance le rover.
 *
 * Tous les nœuds partagent un seul processus et un seul exécuteur : leurs fonctions passent l'une
 * après l'autre dans le même thread. Aucune ne doit donc attendre, sinon tout le rover attend.
 * Les capteurs lents ont chacun leur propre thread.
 *
 * @param argc nombre d'arguments.
 * @param argv arguments, dont `--ros-args --params-file ...` pour les réglages.
 * @return 0 après un arrêt normal (Ctrl+C), 2 si un réglage est faux, 1 pour toute autre erreur.
 */
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        run();
    } catch (const robot_common::ConfigError &e) {
        RCLCPP_FATAL(rclcpp::get_logger("robot"), "Réglage à corriger dans robot.yaml. %s",
                     e.what());
        code = EXIT_CONFIG;
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("robot"), "Arrêt du programme : %s", e.what());
        code = EXIT_FAILURE;
    }
    rclcpp::shutdown();
    return code;
}
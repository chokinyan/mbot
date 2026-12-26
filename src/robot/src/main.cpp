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

#include <rclcpp/rclcpp.hpp>

/**
 * @brief Lance le rover.
 *
 * Tous les nœuds partagent un seul processus et un seul exécuteur : leurs fonctions passent l'une
 * après l'autre dans le même thread. Aucune ne doit donc attendre, sinon tout le rover attend.
 * Les capteurs lents ont chacun leur propre thread.
 *
 * @param argc nombre d'arguments.
 * @param argv arguments, dont `--ros-args --params-file ...` pour les réglages.
 * @return 0 après un arrêt normal (Ctrl+C).
 */
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    {
        // motor crée la liaison avec le Mega, les trois autres la partagent
        const auto motor = std::make_shared<robot::motor::MotorNode>();
        const std::vector<rclcpp::Node::SharedPtr> nodes = {
            std::make_shared<robot::RoverNode>(),
            std::make_shared<robot::DebugNode>(),
            std::make_shared<robot::sensor::SensorNode>(),
            std::make_shared<robot::sensor::ImuNode>(),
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
        executor.spin(); // ne revient qu'à l'arrêt du programme
    } // les nodes s'arrêtent ici : moteurs et lidar coupés avant shutdown
    rclcpp::shutdown();
    return 0;
}

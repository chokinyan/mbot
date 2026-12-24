#pragma once

#include "robot/driver/hcsr04.hpp"
#include "robot/node.hpp"

#include <array>
#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/ultra_son.hpp>

namespace robot::sensor {

class UltrasonNode : public rclcpp::Node {
  public:
    explicit UltrasonNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~UltrasonNode() override;

  private:
    void run(); // boucle du thread : les capteurs l'un après l'autre

    std::array<driver::HcSr04, ULTRASON_NUMBERS> sensors_;
    rclcpp::Publisher<robot_interfaces::msg::UltraSon>::SharedPtr pub_;
    std::atomic<bool> stop_{false};
    std::thread thread_; // attendre l'écho bloque : jamais dans l'exécuteur partagé
};

} // namespace robot::sensor

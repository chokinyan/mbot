#pragma once

#include "robot/driver/bno08x.hpp"

#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/imu.hpp>

namespace robot::sensor {

class ImuNode : public rclcpp::Node {
  public:
    explicit ImuNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~ImuNode() override;

  private:
    void run(); // boucle du thread : connexion, lecture, reconnexion
    void publish(const driver::Orientation &o);

    driver::Bno08x sensor_;
    rclcpp::Publisher<robot_interfaces::msg::Imu>::SharedPtr pub_;
    std::atomic<bool> stop_{false};
    std::thread thread_; // l'I2C peut attendre : jamais dans l'exécuteur partagé
};

} // namespace robot::sensor

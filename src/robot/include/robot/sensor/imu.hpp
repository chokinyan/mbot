#pragma once

#include "robot/driver/bno08x.hpp"

#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/imu.hpp>
#include <robot_interfaces/msg/imu_event.hpp>
#include <robot_interfaces/msg/imu_motion.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace robot::sensor {

class ImuNode : public rclcpp::Node {
  public:
    explicit ImuNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~ImuNode() override;

  private:
    void run(); // boucle du thread : connexion, lecture, reconnexion
    void publish(const driver::Orientation &o);
    void publish(const driver::ImuEvent &e);
    void reportUnconfirmed();

    // Un service demandé dans l'exécuteur, exécuté par le thread du capteur
    using Trigger = std_srvs::srv::Trigger;
    rclcpp::Service<Trigger>::SharedPtr addService(const std::string &name,
                                                   std::function<bool()> action);
    void serve(bool ready);
    std::mutex requests_mutex_;
    std::deque<std::function<void(bool ready)>> requests_;

    driver::Bno08x sensor_;
    double moving_gyro_ = 0, moving_accel_ = 0;
    std::chrono::steady_clock::time_point last_motion_{};
    rclcpp::Publisher<robot_interfaces::msg::Imu>::SharedPtr pub_;
    rclcpp::Publisher<robot_interfaces::msg::ImuMotion>::SharedPtr motion_pub_;
    rclcpp::Publisher<robot_interfaces::msg::ImuEvent>::SharedPtr event_pub_;
    rclcpp::Service<Trigger>::SharedPtr save_service_, zero_service_;
    std::atomic<bool> stop_{false};
    std::thread thread_; // l'I2C peut attendre : jamais dans l'exécuteur partagé
};

} // namespace robot::sensor

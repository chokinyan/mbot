#pragma once

#include "robot/driver/ydlidar_x4.hpp"

#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/lidar.hpp>

namespace robot::sensor {

class LidarNode : public rclcpp::Node {
  public:
    explicit LidarNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~LidarNode() override;

  private:
    void run(); // boucle du thread : connexion, lecture, reconnexion
    void publish(const driver::LidarScan &scan);

    driver::YdlidarX4 sensor_;
    double angle_offset_deg_ = 0;
    rclcpp::Publisher<robot_interfaces::msg::Lidar>::SharedPtr pub_;
    std::atomic<bool> stop_{false};
    std::thread thread_; // le flux série doit être vidé en continu
};

} // namespace robot::sensor

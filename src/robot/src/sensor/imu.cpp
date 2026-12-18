#include "robot/sensor/imu.hpp"
#include "robot/node.hpp"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace std::chrono_literals;

namespace robot::sensor {

ImuNode::ImuNode(const rclcpp::NodeOptions &options) : Node("imu", options) {
    pub_ = create_publisher<robot_interfaces::msg::Imu>(robot::IMU_TOPIC, rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(20ms, [this]() { publish(); });
}

void ImuNode::publish() {
    robot_interfaces::msg::Imu msg;
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";
    // à remplir avec la vraie mesure
    pub_->publish(msg);
}

void ImuNode::initI2C() {
    const char *device = "/dev/i2c-0"; // a changer sur le raspi par -1
    const int interface = 0x4A;        // peut aussi etre 4B

    int file = open(device, O_RDWR);
    if (file < 0) {
        RCLCPP_WARN(get_logger(), "Failed to open the I2C bus.\n");
        return;
    }

    if (ioctl(file, I2C_SLAVE, interface) < 0) {
        RCLCPP_WARN(get_logger(), "Faild to acquire bus address\n");
        close(file);
        return;
    }

    uint8_t byte[4] = {0};
    ssize_t bytesRead = read(file, byte, 4);

    if (!(bytesRead == sizeof(byte))) {
        RCLCPP_WARN(get_logger(), "Faild to read data\n");
        close(file);
        return;
    }

    uint8_t len = ((byte[0] | byte[1]) << 8) & 0x7FFF;
    uint8_t canal = byte[2];

    if (!len) {
        RCLCPP_INFO(get_logger(), "Pas de chose a lire sur l'IMU\n");
        return;
    }

    

    close(file);
}

} // namespace robot::sensor

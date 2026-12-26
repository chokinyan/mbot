// Les vrais nœuds ensemble, du topic debug_cmd jusqu'aux octets reçus par un Mega simulé.
#include "fake_mega.hpp"
#include "robot/motor/angular.hpp"
#include "robot/motor/encoder.hpp"
#include "robot/motor/motor.hpp"
#include "robot/motor/speed.hpp"
#include "robot/node.hpp"
#include "robot/rover.hpp"
#include "robot/sensor/imu.hpp"
#include "robot/sensor/sensor.hpp"
#include "simulated_imu.hpp"

#include <robot_common/params.hpp>

using namespace std::chrono_literals;
using namespace robot_interfaces::msg;
using robot_common::ConfigError;

static rclcpp::NodeOptions with(std::vector<rclcpp::Parameter> parameters) {
    return rclcpp::NodeOptions().parameter_overrides(std::move(parameters));
}

class Rover : public testing::Test {
  protected:
    Rover() {
        auto simulated = std::make_unique<SimulatedImu>();
        imu = simulated.get();
        imu->sim.quat[0] = imu->sim.quat[1] = imu->sim.quat[2] = 0; // à plat
        imu->sim.quat[3] = 16384 - 1;
        const auto motor = std::make_shared<robot::motor::MotorNode>(
            with({{"port", std::string(mega.path)}, {"max_speed", 0.3}}));
        nodes = {
            motor,
            std::make_shared<robot::motor::SpeedNode>(motor->link()),
            std::make_shared<robot::motor::AngularNode>(motor->link()),
            std::make_shared<robot::motor::EncoderNode>(motor->link()),
            std::make_shared<robot::RoverNode>(),
            std::make_shared<robot::sensor::SensorNode>(),
            std::make_shared<robot::sensor::ImuNode>(rclcpp::NodeOptions(), std::move(simulated)),
            probe};
        for (const auto &node : nodes)
            executor.add_node(node);
        orders = probe->create_publisher<DriveCmd>(robot::DEBUG_CMD_TOPIC, 10);
        lidar = probe->create_publisher<Lidar>(robot::LIDAR_TOPIC, rclcpp::SensorDataQoS());
        main_sub = probe->create_subscription<RoverState>(
            robot::MAIN_TOPIC, rclcpp::SensorDataQoS(), [this](const RoverState &m) { state = m; });
        sensor_sub =
            probe->create_subscription<Sensors>(robot::SENSOR_TOPIC, rclcpp::SensorDataQoS(),
                                                [this](const Sensors &m) { sensors = m; });
    }

    // Fait vivre le rover ; v : ordre répété 20 fois par seconde, NaN = aucun ordre.
    void run(std::chrono::milliseconds duration, float v = NAN) {
        const auto end = std::chrono::steady_clock::now() + duration;
        for (int i = 0; std::chrono::steady_clock::now() < end; ++i) {
            if (i % 5 == 0) {
                if (!std::isnan(v)) {
                    DriveCmd order;
                    order.v = v;
                    orders->publish(order);
                }
                if (mega_alive)
                    mega.answer(MegaState{});
            }
            executor.spin_all(50ms); // comme spin() : traite tous les messages en attente
            std::this_thread::sleep_for(10ms);
        }
        EXPECT_TRUE(mega.last(cmd));
    }

    void shakeByHand(bool on) {
        const std::lock_guard lock(imu->mutex);
        imu->sim.gyro[2] = on ? 512 : 0; // 1 rad/s
    }

    FakeMega mega;
    MegaCmd cmd{};
    bool mega_alive = true;
    SimulatedImu *imu = nullptr; // appartient à ImuNode
    rclcpp::Node::SharedPtr probe = std::make_shared<rclcpp::Node>("essai");
    std::vector<rclcpp::Node::SharedPtr> nodes;
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Publisher<DriveCmd>::SharedPtr orders;
    rclcpp::Publisher<Lidar>::SharedPtr lidar;
    rclcpp::Subscription<RoverState>::SharedPtr main_sub;
    rclcpp::Subscription<Sensors>::SharedPtr sensor_sub;
    RoverState state;
    Sensors sensors;
};

TEST_F(Rover, RouleSurOrdrePuisSArreteSansOrdre) {
    run(1500ms, 0.2f);
    EXPECT_EQ(cmd.flags, MEGA_CMD_ENABLE);
    for (const int16_t speed : cmd.speed_mm_s)
        EXPECT_NEAR(speed, 200, 1);
    EXPECT_TRUE(state.mega_ok);
    EXPECT_TRUE(state.imu_ok);
    EXPECT_FALSE(state.lidar_ok);

    run(500ms, 5.0f); // trop vite : limité par max_speed
    EXPECT_NEAR(cmd.speed_mm_s[0], 300, 1);

    run(1000ms);
    EXPECT_EQ(cmd.speed_mm_s[0], 0);

    mega_alive = false;
    run(1000ms);
    EXPECT_FALSE(state.mega_ok);
}

TEST_F(Rover, PorteIgnoreLesOrdresPuisRepart) {
    run(2500ms);
    EXPECT_FALSE(state.lifted);
    shakeByHand(true);
    run(1200ms);
    EXPECT_TRUE(state.lifted);
    run(700ms, 0.2f);
    EXPECT_EQ(cmd.speed_mm_s[0], 0);
    shakeByHand(false);
    run(3000ms, 0.2f);
    EXPECT_FALSE(state.lifted);
    EXPECT_NEAR(cmd.speed_mm_s[0], 200, 1);
}

TEST_F(Rover, ObstacleLePlusProche) {
    Lidar tour;
    tour.angle_increment_deg = 1;
    tour.ranges_m.assign(360, 0.0f); // 0 = pas de mesure, ne compte pas
    tour.ranges_m[10] = 3.0f;
    tour.ranges_m[270] = 0.8f;
    for (int i = 0; i < 5; ++i) {
        lidar->publish(tour);
        run(100ms);
    }
    EXPECT_TRUE(sensors.lidar_ok);
    EXPECT_FLOAT_EQ(sensors.lidar_nearest_m, 0.8f);
    EXPECT_FLOAT_EQ(sensors.lidar_nearest_deg, 270);
    run(1200ms);
    EXPECT_FALSE(sensors.lidar_ok);
}

TEST_F(Rover, ServiceDeLImuPresenteOuAbsente) {
    using Trigger = std_srvs::srv::Trigger;
    const auto client = probe->create_client<Trigger>("/imu/save_calibration");
    const auto ask = [&] {
        auto answer =
            client->async_send_request(std::make_shared<Trigger::Request>()).future.share();
        EXPECT_EQ(executor.spin_until_future_complete(answer, 5s),
                  rclcpp::FutureReturnCode::SUCCESS);
        return answer.get()->success;
    };
    run(800ms);
    EXPECT_TRUE(ask());
    {
        const std::lock_guard lock(imu->mutex);
        imu->sim.present = false;
    }
    run(1500ms);
    EXPECT_FALSE(ask());
}

TEST(Reglages, FauxDoncExpliques) {
    using robot::motor::MotorNode;
    EXPECT_THROW(MotorNode(with({{"servo_ids", std::vector<int64_t>{1, 3, 4}}})), ConfigError);
    EXPECT_THROW(MotorNode(with({{"servo_ids", std::vector<int64_t>{1, 2, 4, 6}}})), ConfigError);
    EXPECT_THROW(MotorNode(with({{"servo_ids", std::vector<int64_t>{1, 1, 4, 6}}})), ConfigError);
    EXPECT_THROW(MotorNode(with({{"max_speed", "vite"}})), ConfigError);
    EXPECT_THROW(robot::RoverNode(with({{"tipped_deg", 500}})), ConfigError);
    EXPECT_NO_THROW(robot::RoverNode(with({{"tipped_deg", 45}}))); // sans « .0 »
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}

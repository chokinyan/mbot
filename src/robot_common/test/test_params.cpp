#include "robot_common/params.hpp"

#include <gtest/gtest.h>

using namespace robot_common;

static rclcpp::Node::SharedPtr nodeWith(std::vector<rclcpp::Parameter> overrides) {
    return std::make_shared<rclcpp::Node>(
        "essai", rclcpp::NodeOptions().parameter_overrides(std::move(overrides)));
}

TEST(Params, UnEntierConvientPourUnNombre) {
    const auto node = nodeWith({{"a", 45}, {"b", 45.5}});
    EXPECT_DOUBLE_EQ(number(*node, "a", 1, 0, 90, ""), 45);
    EXPECT_DOUBLE_EQ(number(*node, "b", 1, 0, 90, ""), 45.5);
    EXPECT_DOUBLE_EQ(number(*node, "absent", 7, 0, 90, ""), 7);
}

TEST(Params, ErreursExpliquees) {
    const auto node = nodeWith({{"texte", "vite"}, {"grand", 100}, {"b", 1}, {"i", 9}, {"d", 1.5}});
    EXPECT_THROW(number(*node, "texte", 1, 0, 90, ""), ConfigError);
    EXPECT_THROW(setting(*node, "b", true, ""), ConfigError);
    EXPECT_THROW(integer(*node, "i", 1, 0, 5, ""), ConfigError);
    EXPECT_THROW(integer(*node, "d", 1, 0, 5, ""), ConfigError);
    try {
        number(*node, "grand", 1, 0, 90, "degrés");
        FAIL();
    } catch (const ConfigError &e) {
        EXPECT_STREQ(e.what(), "essai : « grand » doit être un nombre entre 0 et 90 (degrés)");
    }
}

TEST(Params, FauteDeFrappeSignalee) {
    const auto node = nodeWith({{"i2c_adress", 74}, {"i2c_address", 75}});
    EXPECT_EQ(integer(*node, "i2c_address", 74, 0, 127, ""), 75);
    EXPECT_EQ(warnUnknown(*node), 1);
}

TEST(Params, LectureSeule) {
    const auto node = nodeWith({});
    setting(*node, "actif", true, "");
    EXPECT_FALSE(node->set_parameter({"actif", false}).successful);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}

// SPDX-License-Identifier: MPL-2.0
#include <gtest/gtest.h>

#include <aero_parameters/aero_parameters.hpp>

class AeroParametersTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    static std::shared_ptr<rclcpp::Node> make_node(const std::vector<rclcpp::Parameter> &overrides) {
        return std::make_shared<rclcpp::Node>("test_node", rclcpp::NodeOptions().parameter_overrides(overrides));
    }
};

TEST_F(AeroParametersTest, ReturnsAGivenParameter) {
    auto node = make_node({rclcpp::Parameter("rate_hz", 50.0)});
    EXPECT_DOUBLE_EQ(aero_parameters::require<double>(*node, "rate_hz"), 50.0);
    EXPECT_NO_THROW(aero_parameters::reject_undeclared(*node));
}

TEST_F(AeroParametersTest, MissingParameterThrows) {
    auto node = make_node({});
    EXPECT_THROW(aero_parameters::require<double>(*node, "rate_hz"),
                 rclcpp::exceptions::UninitializedStaticallyTypedParameterException);
}

TEST_F(AeroParametersTest, WrongTypeThrows) {
    auto node = make_node({rclcpp::Parameter("rate_hz", std::string("fast"))});
    EXPECT_THROW(aero_parameters::require<double>(*node, "rate_hz"),
                 rclcpp::exceptions::InvalidParameterTypeException);
}

TEST_F(AeroParametersTest, UnknownParameterThrowsAndIsNamed) {
    auto node = make_node({rclcpp::Parameter("rate_hz", 50.0), rclcpp::Parameter("rate_hzz", 50.0)});
    aero_parameters::require<double>(*node, "rate_hz");
    try {
        aero_parameters::reject_undeclared(*node);
        FAIL() << "expected std::runtime_error";
    } catch (const std::runtime_error &e) {
        EXPECT_NE(std::string(e.what()).find("rate_hzz"), std::string::npos);
    }
}

TEST_F(AeroParametersTest, QosOverridesAreIgnored) {
    auto node = make_node({rclcpp::Parameter("qos_overrides./joy.subscription.depth", 10)});
    EXPECT_NO_THROW(aero_parameters::reject_undeclared(*node));
}

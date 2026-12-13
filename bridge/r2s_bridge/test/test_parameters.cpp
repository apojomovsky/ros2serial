// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "slot_guard.hpp"
#include "r2s_bridge/bridge.hpp"

class BridgeParameters : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  // The table is process-global: the guard fails the test that leaks a
  // slot instead of a later one.
  r2s_bridge::test::SlotLeakGuard leak_guard_;
};

TEST_F(BridgeParameters, DeclaresEverySpecifiedParameterWithItsDefault)
{
    auto node = std::make_shared<r2s_bridge::Bridge>();
    const std::vector<rclcpp::Parameter> expected{
    rclcpp::Parameter("port", "/dev/ttyACM0"),
    rclcpp::Parameter("baud", 115200),
    rclcpp::Parameter("low_latency", true),
    rclcpp::Parameter("hupcl", true),
    rclcpp::Parameter("boot_wait_ms", 2500),
    rclcpp::Parameter("node_map", ""),
    rclcpp::Parameter("expected_node_name", ""),
    rclcpp::Parameter("reconnect_period_ms", 1000),
    rclcpp::Parameter("heartbeat_period_ms", 500),
    rclcpp::Parameter("link_timeout_ms", 2000),
    rclcpp::Parameter("max_resets_per_minute", 10),
    rclcpp::Parameter("max_mcu_params", 255),
    rclcpp::Parameter("mcu_log.max_lines_per_sec", 20),
    rclcpp::Parameter("time_sync.enabled", true),
    rclcpp::Parameter("time_sync.period_ms", 5000),
    rclcpp::Parameter("rate_limit.default_hz", 0.0),
    rclcpp::Parameter("rate_limit.overrides", std::vector<std::string>{}),
    rclcpp::Parameter("tx_budget_pct", 50),
    rclcpp::Parameter("qos_depth", 10),
    rclcpp::Parameter("qos.overrides", std::vector<std::string>{}),
    rclcpp::Parameter("names.allow", std::vector<std::string>{}),
    };

    for (const auto & want : expected) {
    SCOPED_TRACE(want.get_name());
    ASSERT_TRUE(node->has_parameter(want.get_name()));
    EXPECT_EQ(node->get_parameter(want.get_name()), want);
    }
}

TEST_F(BridgeParameters, MalformedQosOverrideThrowsAtConstruction)
{
    rclcpp::NodeOptions options;
    options.append_parameter_override(
      "qos.overrides", std::vector<std::string>{"battery=bogus"});
    EXPECT_THROW(std::make_shared<r2s_bridge::Bridge>(options), std::invalid_argument);
}

TEST_F(BridgeParameters, UnknownQosOptionThrowsAtConstruction)
{
    rclcpp::NodeOptions options;
    options.append_parameter_override(
      "qos.overrides", std::vector<std::string>{"battery=reliable,latched"});
    EXPECT_THROW(std::make_shared<r2s_bridge::Bridge>(options), std::invalid_argument);
}

TEST_F(BridgeParameters, NonsenseMaxMcuParamsThrowsAtConstruction)
{
    rclcpp::NodeOptions options;
    options.append_parameter_override("max_mcu_params", 0);
    EXPECT_THROW(std::make_shared<r2s_bridge::Bridge>(options), std::invalid_argument);
}

// covers: SES-42
TEST_F(BridgeParameters, MalformedNamesAllowThrowsAtConstruction)
{
    rclcpp::NodeOptions options;
    options.append_parameter_override(
      "names.allow", std::vector<std::string>{"pub:battery"});
    EXPECT_THROW(std::make_shared<r2s_bridge::Bridge>(options), std::invalid_argument);
}

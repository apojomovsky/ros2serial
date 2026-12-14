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

TEST_F(BridgeParameters, EveryParameterIsReadOnly)
{
    auto node = std::make_shared<r2s_bridge::Bridge>();
    const std::vector<std::string> names{
    "port", "baud", "low_latency", "hupcl", "boot_wait_ms", "node_map",
    "expected_node_name", "reconnect_period_ms", "heartbeat_period_ms",
    "link_timeout_ms", "max_resets_per_minute", "max_params", "max_services",
    "max_actions", "max_mcu_params", "mcu_log.max_lines_per_sec",
    "time_sync.enabled", "time_sync.period_ms", "rate_limit.default_hz",
    "rate_limit.overrides", "tx_budget_pct", "qos_depth", "qos.overrides",
    "names.allow",
    };
    for (const auto & name : names) {
    SCOPED_TRACE(name);
    ASSERT_TRUE(node->has_parameter(name));
    EXPECT_TRUE(node->describe_parameter(name).read_only);
    }
}

TEST_F(BridgeParameters, RuntimeSetOfBaudFailsWithAReadOnlyReason)
{
    auto node = std::make_shared<r2s_bridge::Bridge>();
    const auto results = node->set_parameters({rclcpp::Parameter("baud", 9600)});
    ASSERT_EQ(results.size(), 1u);
    EXPECT_FALSE(results[0].successful);
    EXPECT_NE(results[0].reason.find("read-only"), std::string::npos);
}

TEST_F(BridgeParameters, RangesApplyWhereTheyApply)
{
    auto node = std::make_shared<r2s_bridge::Bridge>();
    const auto budget = node->describe_parameter("tx_budget_pct");
    ASSERT_EQ(budget.integer_range.size(), 1u);
    EXPECT_EQ(budget.integer_range[0].from_value, 0);
    EXPECT_EQ(budget.integer_range[0].to_value, 100);
    const auto max_params = node->describe_parameter("max_params");
    ASSERT_EQ(max_params.integer_range.size(), 1u);
    EXPECT_EQ(max_params.integer_range[0].from_value, 1);
    EXPECT_EQ(max_params.integer_range[0].to_value, 255);
    const auto sync_period = node->describe_parameter("time_sync.period_ms");
    ASSERT_EQ(sync_period.integer_range.size(), 1u);
    EXPECT_EQ(sync_period.integer_range[0].from_value, 1);
    EXPECT_EQ(sync_period.integer_range[0].to_value, 5000);
    const auto default_hz = node->describe_parameter("rate_limit.default_hz");
    ASSERT_EQ(default_hz.floating_point_range.size(), 1u);
    EXPECT_DOUBLE_EQ(default_hz.floating_point_range[0].from_value, 0.0);
}

TEST_F(BridgeParameters, UnsupportedBaudThrowsAtConstructionNamingTheValue)
{
    rclcpp::NodeOptions options;
    options.append_parameter_override("baud", 12345);
    try {
    std::make_shared<r2s_bridge::Bridge>(options);
    FAIL() << "an unsupported baud opens no bridge";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("12345"), std::string::npos);
    }
}

TEST_F(BridgeParameters, MalformedRateOverrideThrowsAtConstructionNamingTheEntry)
{
    rclcpp::NodeOptions options;
    options.append_parameter_override(
      "rate_limit.overrides", std::vector<std::string>{"battery=bogus"});
    try {
    std::make_shared<r2s_bridge::Bridge>(options);
    FAIL() << "a malformed rate override opens no bridge";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("battery=bogus"), std::string::npos);
    }
}

TEST_F(BridgeParameters, NonsenseMaxMcuParamsThrowsAtConstruction)
{
    // The declared range rejects the override at declaration, naming the
    // parameter, before the bridge reads it.
    rclcpp::NodeOptions options;
    options.append_parameter_override("max_mcu_params", 0);
    EXPECT_THROW(
      std::make_shared<r2s_bridge::Bridge>(options),
      rclcpp::exceptions::InvalidParameterValueException);
}

// covers: SES-42
TEST_F(BridgeParameters, MalformedNamesAllowThrowsAtConstruction)
{
    rclcpp::NodeOptions options;
    options.append_parameter_override(
      "names.allow", std::vector<std::string>{"pub:battery"});
    EXPECT_THROW(std::make_shared<r2s_bridge::Bridge>(options), std::invalid_argument);
}

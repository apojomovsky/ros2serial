// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

#include "slot_guard.hpp"
#include "spin_helper.hpp"

using r2s_bridge::test::spin_node;

#ifndef R2S_BRIDGE_COMPONENT_LIBRARY
#error "R2S_BRIDGE_COMPONENT_LIBRARY must name the built component library"
#endif

class ComponentLoad : public ::testing::Test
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

TEST_F(ComponentLoad, LoadsTheBridgeFromTheBuiltLibrary)
{
    class_loader::ClassLoader loader(R2S_BRIDGE_COMPONENT_LIBRARY);
    const auto names = loader.getAvailableClasses<rclcpp_components::NodeFactory>();
    ASSERT_EQ(names.size(), 1u);
    EXPECT_EQ(names.front(), "rclcpp_components::NodeFactoryTemplate<r2s_bridge::Bridge>");

    auto factory = loader.createInstance<rclcpp_components::NodeFactory>(names.front());
    ASSERT_NE(factory, nullptr);
    // The wrapper owns the node, the way a container keeps its nodes: it
    // stays alive past every use of the interfaces below.
    auto wrapper = factory->create_node_instance(rclcpp::NodeOptions());
    auto node = wrapper.get_node_base_interface();
    ASSERT_NE(node, nullptr);
    EXPECT_EQ(std::string(node->get_name()), "r2s_bridge");

    // The bridge publishes /diagnostics from its poll timer, so a probe that
    // hears one proves the loaded node is alive and spinning.
    auto probe = std::make_shared<rclcpp::Node>("component_load_probe");
    std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
    auto sub = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10,
      [&received](diagnostic_msgs::msg::DiagnosticArray msg) {received.push_back(std::move(msg));});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (received.empty() && std::chrono::steady_clock::now() < deadline) {
      spin_node(node);
      spin_node(probe);
    }
    ASSERT_FALSE(received.empty()) << "the loaded bridge publishes /diagnostics while spinning";
}

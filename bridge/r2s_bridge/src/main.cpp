// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

#include <memory>

#include <rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "r2s_bridge/bridge.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  // One thread keeps every callback serialized, so the link table and the
  // session poll stay on the single-threaded contract they rely on; the
  // events executor wakes on arrivals instead of polling for them (#765).
  auto node = std::make_shared<r2s_bridge::Bridge>();
  rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 1u);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

#include <memory>

#include <rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "r2s_bridge/bridge.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  // One thread runs the node's single mutually exclusive group; the
  // events executor wakes on arrivals instead of polling for them (#765).
  auto node = std::make_shared<r2s_bridge::Bridge>();
  rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 1u);
  executor.add_node(node);
  executor.spin();
  // The waitables report into the executor from their helper threads, so
  // the node and its helpers are torn down before the executor is: the
  // waitable destructor joins its helper, which orders its last report
  // before the executor's teardown.
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}

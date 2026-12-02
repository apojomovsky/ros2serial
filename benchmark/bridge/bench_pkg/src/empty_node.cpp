// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The idle floor for ticket 719: one bare rclcpp node, no publishers, no
// subscriptions, no timers, spun on the default single-threaded executor.
// The bridge benchmark compares its idle CPU against this process.
#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rclcpp::Node>("r2s_bench_empty"));
  rclcpp::shutdown();
  return 0;
}

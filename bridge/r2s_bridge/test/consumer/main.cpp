// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Built and linked, never run: constructing the node needs the installed
// headers to compile and the component library to resolve.
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "r2s_bridge/bridge.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r2s_bridge::Bridge>());
  rclcpp::shutdown();
  return 0;
}

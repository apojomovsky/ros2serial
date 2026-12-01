# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Benchmark-only nodes for ticket 719. This package is built by
# benchmark/bridge/executor_bench.sh into the benchmark workspace and is
# never installed to a ROS workspace, never released and never depended on:
# it links the r2s_bridge component library the bridge build installs.
cmake_minimum_required(VERSION 3.8)
project(r2s_bench_nodes)

find_package(ament_cmake REQUIRED)
find_package(class_loader REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(r2s_bridge REQUIRED)

add_executable(empty_node src/empty_node.cpp)
target_link_libraries(empty_node PUBLIC rclcpp::rclcpp)
target_compile_options(empty_node PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(executor_bridge src/executor_bridge.cpp)
target_link_libraries(executor_bridge PUBLIC
  class_loader::class_loader
  rclcpp::rclcpp
  rclcpp_components::component)
target_compile_options(executor_bridge PRIVATE -Wall -Wextra -Wpedantic -Werror)

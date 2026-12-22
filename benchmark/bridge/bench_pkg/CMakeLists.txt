# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Benchmark-only nodes for ticket 719. This package is built by
# benchmark/bridge/executor_bench.sh into the benchmark workspace and is
# never released and never depended on: it links the r2s_bridge component
# library the bridge build installs. The install target below only gives a
# workspace build its install step, so colcon has one to run.
cmake_minimum_required(VERSION 3.22)
project(r2s_bench_nodes)

find_package(action_msgs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(class_loader REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_action REQUIRED)
find_package(rmw REQUIRED)
find_package(r2s_bridge REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)

# R2S_WERROR=ON turns warnings into errors. It stays OFF by default so the
# ROS build farm and users build with warnings on; our own CI passes
# R2S_WERROR=ON, so a new warning from our code still fails a pull request.
option(R2S_WERROR "Treat compiler warnings as errors" OFF)
set(R2S_WERROR_FLAG "")
if(R2S_WERROR)
  set(R2S_WERROR_FLAG -Werror)
endif()

add_executable(empty_node src/empty_node.cpp)
target_link_libraries(empty_node PUBLIC rclcpp::rclcpp)
target_compile_options(empty_node PRIVATE -Wall -Wextra -Wpedantic ${R2S_WERROR_FLAG})

add_executable(executor_bridge src/executor_bridge.cpp)
# The direct branch constructs the node itself, so the main links the
# component library either way.
target_link_libraries(executor_bridge PUBLIC
  class_loader::class_loader
  rclcpp::rclcpp
  rclcpp_components::component
  r2s_bridge::r2s_bridge_component)
target_compile_options(executor_bridge PRIVATE -Wall -Wextra -Wpedantic ${R2S_WERROR_FLAG})

install(TARGETS empty_node executor_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})

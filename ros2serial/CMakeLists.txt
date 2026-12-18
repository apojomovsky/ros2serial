# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The ros2serial umbrella package: no code, so installing it installs the user
# set: the bridge, the generator and the firmware shares they stage from.
cmake_minimum_required(VERSION 3.22)
project(ros2serial)

find_package(ament_cmake REQUIRED)

ament_package()

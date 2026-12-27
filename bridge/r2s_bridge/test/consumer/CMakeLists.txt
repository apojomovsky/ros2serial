# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# A downstream project against the installed bridge, built by
# scripts/isolated-package-build.sh and never by the package itself. Its one
# find_package call is the check: a dependency the bridge's exported target
# names but its config does not load fails here, so add no other call.
cmake_minimum_required(VERSION 3.22)
project(r2s_bridge_consumer LANGUAGES C CXX)

find_package(r2s_bridge REQUIRED)

add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE r2s_bridge::r2s_bridge_component)

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The Converter stand-in for the mutation harness: the session links the
// real converter in the bridge, but that converter plans through the ROS
// introspection libraries the nightly mutation image never installs. The
// session names only field_path beside the constructor, so the stub
// provides those and nothing else; the converter keeps its own harness in
// the bridge tests, and the stub stays out of the Mull score.
#include "r2s_bridge/converter.hpp"

namespace r2s_bridge
{

Converter::Converter() = default;
Converter::~Converter() = default;

std::string Converter::field_path(const std::string &, std::uint8_t)
{
  return {};
}

}  // namespace r2s_bridge

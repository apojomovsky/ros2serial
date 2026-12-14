// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Fuzz target: the bridge router on arbitrary decoded frames, driven by
// bridge_router_harness.hpp through a real node with real type support,
// the fake transport and the manual clock. The router must take any
// frame without crashing, hanging or growing past its documented bounds:
// the announced tables, the MCU parameter cap, the topic queue depths
// and the per-poll log lines; the harness aborts on a broken bound, and
// the sanitizers are the oracle for memory. The transcript seeds open
// with a valid HELLO, so a seeded run gets past the handshake into the
// topic, parameter, service and action walks and connected traffic.
#include <cstddef>
#include <cstdint>

#include "bridge_router_harness.hpp"

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t * data, std::size_t size)
{
  r2s_bridge::fuzz::drive_bridge_router(data, size);
  return 0;
}

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The node's ROS-time helpers over the fake port: an unsynced stamp reads
 * zero, and a correction anchors the shared clock the stamp returns. This
 * file stays apart from the runtime tests because the handwritten fixture
 * defines the bundled C structs itself, so the real Time header cannot
 * share a translation unit with it. */
#include <stdint.h>

/* The fake port's header carries no C linkage guard, and this file is C++. */
extern "C" {
#include "fake_port.h"
}
#include <builtin_interfaces/msg/time.hpp>
#include "r2s/r2s.h"
#include "r2s/runtime.hpp"
#include "unity.h"

void test_runtime_stamp_without_correction_reads_zero_and_unsynced(void)
{
  r2s::Node node("base_controller");

  TEST_ASSERT_FALSE(node.time_synced());
  builtin_interfaces::msg::Time stamp = node.stamp();
  TEST_ASSERT_EQUAL_INT32(0, stamp.sec);
  TEST_ASSERT_EQUAL_UINT32(0u, stamp.nanosec);
}

void test_runtime_stamp_with_correction_returns_the_shared_clock(void)
{
  r2s::Node node("base_controller");

  fake_port_set_tick(1234u);
  r2s_time_note_correction(1000u, 1700000000, 500000000u, 0);
  TEST_ASSERT_TRUE(node.time_synced());
  builtin_interfaces::msg::Time stamp = node.stamp();
  TEST_ASSERT_EQUAL_INT32(1700000000, stamp.sec);
  TEST_ASSERT_EQUAL_UINT32(734000000u, stamp.nanosec);
}

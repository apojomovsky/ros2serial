// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Unity calls these around every test: each one starts from a reset core and
 * a reset fake port, and fails if the core wrote past tx_free unnoticed. */
#include "fake_port.h"
#include "r2s/r2s.h"
#include "r2s/r2s_tx.h"
#include "unity.h"

void setUp(void)
{
  /* The port first: a module reset anchors its timers at the current
   * tick, so the suite's near-wrap leg starts every timer at its base. */
  fake_port_reset();
  r2s_test_reset();
}

void tearDown(void)
{
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(0, fake_port_take_overruns(), "core wrote past tx_free");
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(
    0, r2s_tx_test_take_end_failures(), "tx_end failed unexpectedly");
}

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* r2s_test_reset(): every stateful core module adds its reset and a
 * dirty-reset-check test here when it lands (C5 onwards). */
#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_params.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_topics.h"
#include "r2s/r2s_tx.h"
#include "unity.h"

void test_test_reset_is_callable_in_test_builds(void)
{
  r2s_test_reset();
}

void test_test_reset_clears_the_session_link_state(void)
{
  r2s_session_advance_tx_seq(0);
  r2s_session_advance_tx_seq(0);
  r2s_test_reset();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_session_tx_seq(0));
}

void test_test_reset_clears_the_params(void)
{
  static r2s_param_t one[] = {
    {"led", R2S_PARAM_BOOL, 0u, 0u, {.b = 1u}, {.b = 0u}},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_params_configure(one, 1));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_params_count());

  r2s_test_reset();

  TEST_ASSERT_EQUAL_UINT8(0u, r2s_params_count());
  TEST_ASSERT_NULL(r2s_params_get(0u));
}

void test_test_reset_clears_the_topics(void)
{
  static const r2s_topic_t one[] = {
    {0x10u, 0x00u, {0u}, "t", "n"},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure_ram(one, 1));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_count());

  r2s_test_reset();

  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(0x10u));
}

void test_test_reset_clears_the_framer(void)
{
  uint8_t wire[R2S_FRAMER_RX_CAPACITY + 1u];
  uint8_t stray = 0xaa;
  r2s_frame_t frame;
  uint16_t len;

  fake_port_queue_rx_hex("01 00");
  TEST_ASSERT_EQUAL_UINT8(0, r2s_framer_poll(&frame));
  TEST_ASSERT_EQUAL_UINT16(1, r2s_framer_counters()->dropped_frames);

  /* A byte of a frame in progress must not survive the reset: this frame
   * only decodes and checks out if it starts at its first byte. */
  fake_port_queue_rx(&stray, 1);
  TEST_ASSERT_EQUAL_UINT8(0, r2s_framer_poll(&frame));

  r2s_test_reset();

  TEST_ASSERT_EQUAL_UINT16(0, r2s_framer_counters()->rx_frames);
  TEST_ASSERT_EQUAL_UINT16(0, r2s_framer_counters()->crc_errors);
  TEST_ASSERT_EQUAL_UINT16(0, r2s_framer_counters()->rx_overflows);
  TEST_ASSERT_EQUAL_UINT16(0, r2s_framer_counters()->dropped_frames);

  len = r2s_test_frame(wire, 4, 0, NULL, 0);
  fake_port_queue_rx(wire, len);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_framer_poll(&frame));
  TEST_ASSERT_EQUAL_UINT16(1, r2s_framer_counters()->rx_frames);
}

void test_test_reset_clears_the_transmitter(void)
{
  const uint8_t payload[] = {0x22};
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 1u];
  uint16_t expected_len;
  uint16_t len;
  const uint8_t *sent;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 3u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(0x11));

  r2s_test_reset();
  fake_port_tx_clear();

  /* The half-written frame must not survive the reset: the next frame is
   * what its own topic, sequence and payload make, with nothing before it. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(payload[0]));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_end());

  expected_len = r2s_test_frame(expected, 16, 0, payload, sizeof payload);
  sent = fake_port_tx(&len);
  R2S_ASSERT_BYTES(expected, expected_len, sent, len, "frame after the reset");
}

void test_test_reset_clears_the_dispatch_depth(void)
{
  /* An entered dispatch must not survive the reset: the next spin serves. */
  r2s_dispatch_enter();
  TEST_ASSERT_TRUE(r2s_in_dispatch() != 0u);

  r2s_test_reset();

  TEST_ASSERT_EQUAL_UINT8(0u, r2s_in_dispatch());
}

void test_dispatch_enter_saturates_instead_of_wrapping(void)
{
  uint16_t i;

  /* Past 255 nested enters the depth must still read busy, so a spin
   * keeps refusing instead of slipping through a wrapped zero. */
  for (i = 0u; i < 300u; i++) {
    r2s_dispatch_enter();
  }
  TEST_ASSERT_TRUE(r2s_in_dispatch() != 0u);

  r2s_test_reset();
}

void test_dispatch_enter_at_capacity_stays_busy(void)
{
  uint16_t i;

  /* The 256th enter is the one that would wrap a saturated counter back
   * to zero: at exactly 256 enters the link must still read busy. */
  for (i = 0u; i < 256u; i++) {
    r2s_dispatch_enter();
  }
  TEST_ASSERT_TRUE(r2s_in_dispatch() != 0u);

  r2s_test_reset();
}

void test_dispatch_exit_at_zero_leaves_the_link_idle(void)
{
  uint16_t i;

  /* An unmatched exit must not wrap the depth: the next spin serves. */
  r2s_dispatch_exit();
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_in_dispatch());

  /* Saturating enters then the same count of exits must unwind to idle,
   * not wedge busy on the lost count. */
  for (i = 0u; i < 300u; i++) {
    r2s_dispatch_enter();
  }
  for (i = 0u; i < 300u; i++) {
    r2s_dispatch_exit();
  }
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_in_dispatch());
}

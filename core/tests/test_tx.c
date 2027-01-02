// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The transmit path: one frame out through the fake port, its space reserved
 * before the first byte, its bytes handed over in chunks, and a busy port left
 * alone. */
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_tx.h"
#include "unity.h"

/* Feeds one whole frame through the transmit path. */
static void send(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(topic_id, seq, len));
  for (uint16_t i = 0; i < len; i++) {
    TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(payload[i]));
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_end());
}

/* The bytes the port captured must be the frame the frame maker builds, which
 * is the wire form of FRM-2 with the check of CHK-3. */
static void assert_sent(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 1u];
  uint16_t expected_len = r2s_test_frame(expected, topic_id, seq, payload, len);
  uint16_t got_len;
  const uint8_t *got = fake_port_tx(&got_len);

  R2S_ASSERT_BYTES(expected, expected_len, got, got_len, "frame on the wire");
}

void test_tx_a_frame_is_written_in_the_wire_form(void)
{
  const uint8_t payload[] = {0x00, 0x00, 0xc0, 0x3f};

  send(16, 0, payload, sizeof payload);

  assert_sent(16, 0, payload, sizeof payload);
}

void test_tx_an_empty_payload_still_makes_a_frame(void)
{
  send(4, 9, NULL, 0);

  assert_sent(4, 9, NULL, 0);
}

void test_tx_zero_bytes_become_code_bytes(void)
{
  const uint8_t payload[] = {0x00, 0x00, 0x00};

  send(16, 3, payload, sizeof payload);

  assert_sent(16, 3, payload, sizeof payload);
}

/* A run of 254 non-zero bytes carries its own group code inside the frame. */
void test_tx_a_run_of_254_non_zero_bytes_carries_its_group_code(void)
{
  uint8_t payload[254];

  memset(payload, 0x11, sizeof payload);
  send(16, 1, payload, sizeof payload);

  assert_sent(16, 1, payload, sizeof payload);
}

/* covers: FRM-14 */
void test_tx_the_line_flush_writes_one_delimiter_and_no_frame(void)
{
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 2u];
  const uint8_t payload[] = {0x22};
  uint16_t expected_len;
  uint16_t len;
  const uint8_t *tx;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_flush_line());

  tx = fake_port_tx(&len);
  TEST_ASSERT_EQUAL_UINT16(1, len);
  R2S_ASSERT_BYTES((const uint8_t *)"\x00", 1, tx, len, "the lone delimiter");
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());

  /* The delimiter closes whatever the line held, so the frame after it is
   * its own unit and not a continuation of the empty one. */
  send(16, 0, payload, sizeof payload);
  expected[0] = 0x00u;
  expected_len = r2s_test_frame(expected + 1u, 16, 0, payload, sizeof payload);
  tx = fake_port_tx(&len);
  R2S_ASSERT_BYTES(expected, (uint16_t)(expected_len + 1u), tx, len, "flush then frame");
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: FRM-14 */
void test_tx_the_line_flush_writes_nothing_without_space(void)
{
  fake_port_set_tx_free(0u);

  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY, r2s_tx_flush_line());
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_len());
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_write_calls());
}

/* A delimiter inside a frame would cut it short, so the flush refuses while
 * one is open. */
void test_tx_the_line_flush_refuses_an_active_frame(void)
{
  const uint8_t payload[] = {0x11};

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, sizeof payload));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_flush_line());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(payload[0]));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_end());

  assert_sent(16, 0, payload, sizeof payload);
}

void test_tx_a_busy_port_writes_nothing(void)
{
  const uint8_t payload[] = {0x01, 0x02};
  uint16_t bound = r2s_tx_wire_bound(sizeof payload);

  fake_port_set_tx_free((uint16_t)(bound - 1u));

  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY, r2s_tx_begin(16, 0, sizeof payload));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_len());
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_write_calls());
}

void test_tx_space_for_exactly_the_bound_takes_the_frame(void)
{
  const uint8_t payload[] = {0x11, 0x22, 0x00, 0x33};

  fake_port_set_tx_free(r2s_tx_wire_bound(sizeof payload));

  send(16, 0, payload, sizeof payload);

  assert_sent(16, 0, payload, sizeof payload);
}

void test_tx_a_blocking_port_never_reports_busy(void)
{
  uint8_t payload[300];

  memset(payload, 0x11, sizeof payload);
  TEST_ASSERT_EQUAL_HEX16(0xFFFF, r2s_port_tx_free());

  send(16, 0, payload, sizeof payload);

  assert_sent(16, 0, payload, sizeof payload);
}

/* Every write carries bytes, even when the frame ends on a chunk boundary. */
void test_tx_no_write_is_empty(void)
{
  const uint8_t payload[] = {0x11, 0x22};
  uint16_t len;

  send(16, 0, payload, sizeof payload);
  (void)fake_port_tx(&len);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)((len + R2S_TX_CHUNK - 1u) / R2S_TX_CHUNK),
                             fake_port_tx_write_calls());
}

void test_tx_every_write_is_at_most_one_chunk(void)
{
  uint8_t payload[40];

  memset(payload, 0x11, sizeof payload);
  send(16, 1, payload, sizeof payload);

  TEST_ASSERT_EQUAL_UINT16(R2S_TX_CHUNK, fake_port_tx_write_max());
  TEST_ASSERT_TRUE(fake_port_tx_write_calls() > 1);
}

void test_tx_a_frame_over_the_limit_is_refused_and_writes_nothing(void)
{
  uint16_t too_long = (uint16_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD + 1u);

  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_begin(16, 0, too_long));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_len());
}

/* covers: FRM-11 */
void test_tx_a_frame_at_the_limit_is_accepted(void)
{
  static uint8_t payload[R2S_MAX_FRAME - R2S_TX_OVERHEAD];

  memset(payload, 0x11, sizeof payload);
  send(16, 0, payload, (uint16_t)sizeof payload);

  assert_sent(16, 0, payload, (uint16_t)sizeof payload);
}

/* One byte too many or several: the frame is cut off all the same, and the
 * frame after it is whole. */
void test_tx_a_byte_beyond_the_declared_payload_cuts_the_frame_off(void)
{
  const uint8_t payload[] = {0x11};
  r2s_frame_t frame;
  uint16_t len;
  uint16_t extra;
  uint16_t i;

  for (extra = 1u; extra <= 3u; extra++) {
    const uint8_t *tx;

    fake_port_tx_clear();
    TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 1u));
    TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(payload[0]));
    for (i = 0u; i < extra; i++) {
      TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_byte(0x22));
    }
    TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
    TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());

    tx = fake_port_tx(&len);
    TEST_ASSERT_TRUE(len > 0u);
    TEST_ASSERT_EQUAL_HEX8(0x00, tx[len - 1u]);
    fake_port_queue_rx(tx, len);
    TEST_ASSERT_EQUAL_UINT8(0, r2s_framer_poll(&frame));
    TEST_ASSERT_EQUAL_UINT16(extra, r2s_framer_counters()->dropped_frames);
  }

  fake_port_tx_clear();
  send(16, 0, payload, sizeof payload);
  assert_sent(16, 0, payload, sizeof payload);
}

void test_tx_a_short_payload_is_cut_off_and_refused(void)
{
  r2s_frame_t frame;
  uint16_t len;
  const uint8_t *tx;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 3u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(0x11));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());

  tx = fake_port_tx(&len);
  TEST_ASSERT_TRUE(len > 0u);
  TEST_ASSERT_EQUAL_HEX8(0x00, tx[len - 1u]);

  /* The receiver drops the cut-off frame and starts the next one after its
   * delimiter, so the following frame is not glued onto it. */
  fake_port_queue_rx(tx, len);
  TEST_ASSERT_EQUAL_UINT8(0, r2s_framer_poll(&frame));
  TEST_ASSERT_EQUAL_UINT16(1, r2s_framer_counters()->dropped_frames);
}

/* The refused bytes would fill a chunk and still fit the declared payload, so
 * only the mark can refuse them. */
void test_tx_a_spoiled_frame_refuses_every_further_byte(void)
{
  const uint8_t cut_off[] = {0x10, 0x01, 0x11, 0x00};
  uint16_t declared = (uint16_t)(2u * R2S_TX_CHUNK + 1u);
  uint16_t len;
  uint16_t i;
  const uint8_t *tx;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(0x10, 0x01, declared));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(0x11));
  r2s_tx_spoil();
  for (i = 0u; i < 2u * R2S_TX_CHUNK; i++) {
    TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_byte(0x22));
  }
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());

  tx = fake_port_tx(&len);
  R2S_ASSERT_BYTES(cut_off, sizeof cut_off, tx, len, "the cut-off frame");
}

void test_tx_starts_a_frame_only_when_none_is_active(void)
{
  const uint8_t payload[] = {0x33};

  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_byte(0x11));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_len());

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY, r2s_tx_begin(16, 1, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(payload[0]));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_end());

  assert_sent(16, 0, payload, sizeof payload);
}

void test_tx_the_wire_bound_counts_the_group_code_and_delimiters(void)
{
  /* Decoded bytes, one code byte per 254 of them, and the two delimiters. */
  TEST_ASSERT_EQUAL_UINT16(6u, r2s_tx_wire_bound(0u));
  TEST_ASSERT_EQUAL_UINT16(257u, r2s_tx_wire_bound(250u));
  TEST_ASSERT_EQUAL_UINT16(258u, r2s_tx_wire_bound(251u));
  TEST_ASSERT_EQUAL_UINT16(516u, r2s_tx_wire_bound(508u));
}

void test_tx_a_frame_after_an_abandoned_one_encodes_clean(void)
{
  const uint8_t payload[] = {0x00};

  /* Abandoning a frame leaves the encoder holding a dirty run: only the
   * next begin resets it, so the frame after it still encodes clean. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 3u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(0x11));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
  fake_port_tx_clear();
  send(16, 1, payload, sizeof payload);

  assert_sent(16, 1, payload, sizeof payload);
}

void test_tx_an_end_short_of_its_length_reaches_the_suite_hook(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 3u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_byte(0x11));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
  TEST_ASSERT_EQUAL_UINT16(0, r2s_tx_test_take_end_failures());
}

void test_tx_a_sent_frame_decodes_back_to_its_payload(void)
{
  const uint8_t payload[] = {0xde, 0xad, 0x00, 0xbe, 0xef};
  r2s_frame_t frame;
  uint16_t len;
  const uint8_t *tx;

  send(16, 7, payload, sizeof payload);

  tx = fake_port_tx(&len);
  fake_port_queue_rx(tx, len);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_framer_poll(&frame));
  TEST_ASSERT_EQUAL_UINT16(R2S_TX_OVERHEAD + sizeof payload, frame.len);
  TEST_ASSERT_EQUAL_HEX8(16, frame.data[0]);
  TEST_ASSERT_EQUAL_HEX8(7, frame.data[1]);
  R2S_ASSERT_BYTES(payload, sizeof payload, frame.data + 2, sizeof payload, "payload");
}

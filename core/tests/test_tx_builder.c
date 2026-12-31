// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The frame builder: one field-writing pass counts bytes in measure mode and
 * writes them in emit mode, so the length a begin reserves always matches the
 * bytes the emit pass feeds. */
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_tx.h"
#include "unity.h"

/* The same fields both passes write: one byte, one u16, one u32, a two-byte
 * varint and a two-letter string, twelve payload bytes in all. */
static void write_fields(r2s_tx_builder_t *b)
{
  r2s_tx_builder_byte(b, 0x01u);
  r2s_tx_builder_u16(b, 0x0203u);
  r2s_tx_builder_u32(b, 0x04050607u);
  r2s_tx_builder_varint(b, 0x80u);
  r2s_tx_builder_string(b, "hi", 2u);
}

void test_tx_builder_measure_counts_without_touching_the_wire(void)
{
  r2s_tx_builder_t b;

  r2s_tx_builder_begin(&b, 1u);
  write_fields(&b);
  TEST_ASSERT_EQUAL_UINT32(12u, r2s_tx_builder_len(&b));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_len());
}

void test_tx_builder_emit_writes_what_measure_counted(void)
{
  static const uint8_t payload[] = {
    0x01u, 0x03u, 0x02u, 0x07u, 0x06u, 0x05u, 0x04u, 0x80u, 0x01u, 0x02u, 'h', 'i',
  };
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 1u];
  r2s_tx_builder_t m;
  r2s_tx_builder_t e;
  uint32_t len = 0u;
  uint16_t expected_len = 0u;
  uint16_t got_len = 0u;
  const uint8_t *got = NULL;

  r2s_tx_builder_begin(&m, 1u);
  write_fields(&m);
  len = r2s_tx_builder_len(&m);
  TEST_ASSERT_EQUAL_UINT32(sizeof payload, len);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, (uint16_t)len));
  r2s_tx_builder_begin(&e, 0u);
  write_fields(&e);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, e.status);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_end());

  expected_len = r2s_test_frame(expected, 16, 0, payload, sizeof payload);
  got = fake_port_tx(&got_len);
  R2S_ASSERT_BYTES(expected, expected_len, got, got_len, "measured frame on the wire");
}

void test_tx_builder_emit_past_the_reserved_length_reports_bounds(void)
{
  r2s_tx_builder_t m;
  r2s_tx_builder_t e;
  uint32_t len = 0u;

  r2s_tx_builder_begin(&m, 1u);
  write_fields(&m);
  len = r2s_tx_builder_len(&m);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, (uint16_t)(len - 1u)));
  r2s_tx_builder_begin(&e, 0u);
  write_fields(&e);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, e.status);
  /* The twelfth byte never reaches the wire, and the end cuts the frame off. */
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
}

void test_tx_builder_bytes_reject_a_null_read_in_emit_mode(void)
{
  r2s_tx_builder_t b;

  r2s_tx_builder_begin(&b, 0u);
  r2s_tx_builder_bytes(&b, NULL, 2u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, b.status);
}

/* The refused read comes after every declared byte, so only the failure
 * itself can cut the frame off. */
void test_tx_builder_a_null_read_at_the_declared_length_cuts_the_frame_off(void)
{
  r2s_tx_builder_t e;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 1u));
  r2s_tx_builder_begin(&e, 0u);
  r2s_tx_builder_byte(&e, 0xAAu);
  r2s_tx_builder_bytes(&e, NULL, 2u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, e.status);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
}

void test_tx_builder_varint_sizes_follow_the_value(void)
{
  r2s_tx_builder_t b;

  r2s_tx_builder_begin(&b, 1u);
  r2s_tx_builder_varint(&b, 5u);
  r2s_tx_builder_varint(&b, 0x80u);
  r2s_tx_builder_varint(&b, 0xFFFFu);
  TEST_ASSERT_EQUAL_UINT32(6u, r2s_tx_builder_len(&b));
}

void test_tx_builder_measure_rejects_a_null_read_without_counting(void)
{
  r2s_tx_builder_t b;

  r2s_tx_builder_begin(&b, 1u);
  r2s_tx_builder_bytes(&b, NULL, 2u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, b.status);
  TEST_ASSERT_EQUAL_UINT32(0u, r2s_tx_builder_len(&b));
}

void test_tx_builder_emit_failure_stops_later_fields(void)
{
  static const uint8_t tail[] = {0xAAu, 0xBBu};
  r2s_tx_builder_t e;

  /* One byte reserved: the second byte has nowhere to go, and the fields
   * after the failure never reach the wire. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_tx_begin(16, 0, 1u));
  r2s_tx_builder_begin(&e, 0u);
  r2s_tx_builder_byte(&e, 0xAAu);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, e.status);
  r2s_tx_builder_byte(&e, 0xBBu);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, e.status);
  r2s_tx_builder_byte(&e, 0xCCu);
  r2s_tx_builder_bytes(&e, tail, sizeof tail);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, e.status);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_tx_end());
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
}

void test_tx_builder_zero_length_read_counts_nothing(void)
{
  r2s_tx_builder_t m;
  r2s_tx_builder_t e;

  r2s_tx_builder_begin(&m, 1u);
  r2s_tx_builder_bytes(&m, NULL, 0u);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, m.status);
  TEST_ASSERT_EQUAL_UINT32(0u, r2s_tx_builder_len(&m));

  r2s_tx_builder_begin(&e, 0u);
  r2s_tx_builder_bytes(&e, NULL, 0u);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, e.status);
}

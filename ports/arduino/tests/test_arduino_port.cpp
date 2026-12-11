// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The Arduino glue's host test: the port contract against stub streams,
 * plus the shared handshake conformance through the core. Fails unless the
 * glue reads the selected stream, writes to it, reports blocking TX space,
 * ticks from millis and carries a full handshake. */
#include <stdint.h>
#include <stdio.h>

#include "Arduino.h"
#include "r2s/r2s_port.h"
#include "r2s_arduino_port.h"
#include "r2s_handshake_conformance.h"

#ifdef R2S_TEST_TX_CAP
// Test-only saturation knob, declared here so the shipped port header
// stays untouched; the symbol exists only in test builds of the glue.
extern "C" void r2s_test_set_tx_cap(uint16_t cap);
#endif

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("fail line %d: %s\n", __LINE__, #cond); \
      return 1; \
    } \
  } while (0)

#ifdef R2S_ARDUINO_RX_BUFFERED
/* The chunk the port buffers with: the build's override when run.sh sets
 * one, else the port default. Count assertions scale with it. */
#ifdef R2S_ARDUINO_RX_CHUNK
#define TEST_RX_CHUNK R2S_ARDUINO_RX_CHUNK
#else
#define TEST_RX_CHUNK 64
#endif
#endif

static void reset_all(void)
{
  Serial = StubStream();
  Serial1 = StubStream();
  set_stub_millis(0);
  r2s_arduino_port_test_reset();
}

static int check_default_port_is_serial(void)
{
  const uint8_t hello[] = {'h', 'i'};
  uint8_t buf[8];
  uint16_t got;

  reset_all();
  Serial.push(hello, sizeof hello);
  got = r2s_port_read(buf, sizeof buf);
  CHECK(got == 2u);
  CHECK(buf[0] == (uint8_t)'h' && buf[1] == (uint8_t)'i');
  return 0;
}

static int check_read_stops_at_empty(void)
{
  const uint8_t one[] = {'a'};
  uint8_t buf[8];
  uint16_t got;

  reset_all();
  Serial.push(one, sizeof one);
  got = r2s_port_read(buf, sizeof buf);
  CHECK(got == 1u);
  CHECK(buf[0] == (uint8_t)'a');
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
  CHECK(r2s_port_read(buf, 0u) == 0u);
  return 0;
}

static int check_write_goes_to_serial(void)
{
  const uint8_t out[] = {'o', 'k'};
  uint8_t buf[8];
  uint16_t got;

  reset_all();
  r2s_port_write(out, sizeof out);
  got = r2s_port_read(buf, sizeof buf);
  CHECK(got == 2u);
  CHECK(buf[0] == (uint8_t)'o' && buf[1] == (uint8_t)'k');
  return 0;
}

/* A short Stream::write drops the frame's tail, delimiter included, so the
 * next write starts with a delimiter: the cut frame ends where it was cut
 * instead of gluing to the next frame. */
static int check_short_write_inserts_delimiter_before_next_write(void)
{
  const uint8_t first[] = {'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h'};
  const uint8_t second[] = {'x', 'y'};
  uint8_t buf[8];
  uint16_t got;

  reset_all();
  Serial.write_limit = 3u;
  r2s_port_write(first, sizeof first);
  Serial.write_limit = 256u;
  r2s_port_write(second, sizeof second);
  got = r2s_port_read(buf, sizeof buf);
  CHECK(got == 6u);
  CHECK(buf[0] == (uint8_t)'a' && buf[1] == (uint8_t)'b' &&
    buf[2] == (uint8_t)'c');
  CHECK(buf[3] == 0u);
  CHECK(buf[4] == (uint8_t)'x' && buf[5] == (uint8_t)'y');
  return 0;
}

/* A delimiter that cannot land keeps the flag: the next write retries it,
 * so the cut frame still ends before later bytes run onto the line. The
 * dropped tail itself is gone; only the framing of what follows is saved. */
static int check_delimiter_retries_until_it_lands(void)
{
  const uint8_t first[] = {'a', 'b', 'c', 'd'};
  const uint8_t second[] = {'x', 'y'};
  const uint8_t third[] = {'z'};
  uint8_t buf[8];
  uint16_t got;

  reset_all();
  Serial.write_limit = 2u;
  r2s_port_write(first, sizeof first);
  Serial.write_limit = 0u;
  r2s_port_write(second, sizeof second);
  Serial.write_limit = 256u;
  r2s_port_write(third, sizeof third);
  got = r2s_port_read(buf, sizeof buf);
  CHECK(got == 4u);
  CHECK(buf[0] == (uint8_t)'a' && buf[1] == (uint8_t)'b');
  CHECK(buf[2] == 0u);
  CHECK(buf[3] == (uint8_t)'z');
  return 0;
}

/* Serial.write blocks for space, so the glue reports 0xFFFF even when the
 * ring is nearly full: a whole-frame reservation must never refuse. */
static int check_tx_free_reports_blocking(void)
{
  reset_all();
  Serial.tx_space = 3;
  CHECK(r2s_port_tx_free() == 0xFFFFu);
  Serial.tx_space = 0;
  CHECK(r2s_port_tx_free() == 0xFFFFu);
  return 0;
}

static int check_tick_is_the_millis_counter(void)
{
  reset_all();
  set_stub_millis(1500UL);
  CHECK(r2s_port_tick() == 1500u);
  set_stub_millis(4000000000UL);
  CHECK(r2s_port_tick() == 4000000000u);
  return 0;
}

/* The core reads every interval as after - before, so the tick must cross
 * from 0xFFFFFFFF to 0 with an elapsed count of one, not a two-billion jump. */
static int check_tick_wraps_at_2_32(void)
{
  uint32_t before;
  uint32_t after;

  reset_all();
  set_stub_millis(0xFFFFFFFFUL);
  before = r2s_port_tick();
  set_stub_millis(0UL);
  after = r2s_port_tick();
  CHECK((uint32_t)(after - before) == 1u);
  return 0;
}

static int check_another_port_is_selectable_without_port_code(void)
{
  const uint8_t one[] = {'z'};
  uint8_t buf[8];

  reset_all();
  r2s::detail::arduino_port_begin(Serial1, 115200u);
  Serial.push(one, sizeof one);
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
  Serial1.push(one, sizeof one);
  CHECK(r2s_port_read(buf, sizeof buf) == 1u);
  CHECK(buf[0] == (uint8_t)'z');
  return 0;
}

/* Armed, the port budgets bytes per tick: writes spend the budget and the
 * tick refills it, so a flood past the budget finds the port dry instead
 * of blocking. 0xFFFF disarms back to the blocking report. */
#ifdef R2S_TEST_TX_CAP
static int check_tx_cap_starts_disarmed(void)
{
  reset_all();
  CHECK(r2s_port_tx_free() == 0xFFFFu);
  return 0;
}

static int check_tx_cap_budgets_writes_per_tick(void)
{
  const uint8_t out[] = {'o', 'k'};

  reset_all();
  r2s_test_set_tx_cap(16);
  CHECK(r2s_port_tx_free() == 16u);
  r2s_port_write(out, sizeof out);
  CHECK(r2s_port_tx_free() == 14u);
  set_stub_millis(0);
  CHECK(r2s_port_tx_free() == 14u);
  set_stub_millis(1);
  CHECK(r2s_port_tx_free() == 16u);
  r2s_test_set_tx_cap(0xFFFFu);
  CHECK(r2s_port_tx_free() == 0xFFFFu);
  return 0;
}
#endif

/* A 60-byte frame read one byte at a time costs one chunk refill when the
 * port buffers, and one available plus one read per byte when it does not:
 * the call pattern the buffering exists to change. */
static int check_frame_costs_one_chunk_refill(void)
{
  uint8_t frame[60];
  uint8_t next;

  reset_all();
  for (size_t i = 0; i < sizeof frame; i++) {
    frame[i] = (uint8_t)i;
  }
  Serial.push(frame, sizeof frame);
  Serial.reset_counts();
  for (size_t i = 0; i < sizeof frame; i++) {
    CHECK(r2s_port_read(&next, 1u) == 1u);
    CHECK(next == (uint8_t)i);
  }
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(Serial.read_bytes_calls == (60u + TEST_RX_CHUNK - 1u) / TEST_RX_CHUNK);
  CHECK(Serial.read_calls == 0u);
#else
  CHECK(Serial.read_calls == 60u);
  CHECK(Serial.available_calls == 60u);
#endif
  return 0;
}

/* A frame longer than the chunk read one byte at a time, the framer's
 * pattern: refills cross the chunk boundary mid-frame with no byte lost
 * or repeated. */
static int check_long_frame_one_byte_at_a_time(void)
{
  uint8_t frame[100];
  uint8_t next;

  reset_all();
  for (size_t i = 0; i < sizeof frame; i++) {
    frame[i] = (uint8_t)(i & 0xFFu);
  }
  Serial.push(frame, sizeof frame);
  Serial.reset_counts();
  for (size_t i = 0; i < sizeof frame; i++) {
    CHECK(r2s_port_read(&next, 1u) == 1u);
    CHECK(next == frame[i]);
  }
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(Serial.read_bytes_calls ==
    (100u + TEST_RX_CHUNK - 1u) / TEST_RX_CHUNK);
  CHECK(Serial.read_calls == 0u);
#else
  CHECK(Serial.read_calls == 100u);
  CHECK(Serial.available_calls == 100u);
#endif
  return 0;
}

/* A short driver read still delivers every byte: the port refills until
 * the buffer holds enough or the stream runs dry. */
static int check_short_refill_still_delivers(void)
{
  const uint8_t ten[] = {'0', '1', '2', '3', '4', '5', '6', '7', '8', '9'};
  uint8_t buf[16];
  uint16_t got;

  reset_all();
  Serial.short_read = 3u;
  Serial.push(ten, sizeof ten);
  Serial.reset_counts();
  got = r2s_port_read(buf, sizeof buf);
  CHECK(got == 10u);
  for (size_t i = 0; i < 10u; i++) {
    CHECK(buf[i] == ten[i]);
  }
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(Serial.read_bytes_calls == 4u);
#endif
  return 0;
}

/* A flood past the chunk takes one refill per chunk: 200 bytes in 64-byte
 * refills, with the tail served from the last partial one. */
static int check_flood_past_chunk_refills_per_chunk(void)
{
  uint8_t flood[200];
  uint8_t buf[200];
  uint16_t got;

  reset_all();
  for (size_t i = 0; i < sizeof flood; i++) {
    flood[i] = (uint8_t)(i & 0xFFu);
  }
  Serial.push(flood, sizeof flood);
  Serial.reset_counts();
  got = r2s_port_read(buf, sizeof buf);
  CHECK(got == 200u);
  for (size_t i = 0; i < sizeof flood; i++) {
    CHECK(buf[i] == flood[i]);
  }
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(Serial.read_bytes_calls == (200u + TEST_RX_CHUNK - 1u) / TEST_RX_CHUNK);
#endif
  return 0;
}

/* Nothing waiting means no driver read: the port asks available() once
 * and returns 0 without touching readBytes(). */
static int check_empty_read_makes_no_driver_call(void)
{
  uint8_t buf[8];

  reset_all();
  Serial.reset_counts();
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(Serial.read_bytes_calls == 0u);
  CHECK(Serial.read_calls == 0u);
#endif
  return 0;
}

/* A zero-length read makes no driver call even with bytes waiting, and
 * the waiting bytes are still there afterwards. */
static int check_zero_length_read_makes_no_call(void)
{
  const uint8_t one[] = {'q'};
  uint8_t buf[8];

  reset_all();
  Serial.push(one, sizeof one);
  Serial.reset_counts();
  CHECK(r2s_port_read(buf, 0u) == 0u);
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(Serial.read_bytes_calls == 0u);
  CHECK(Serial.read_calls == 0u);
#endif
  CHECK(r2s_port_read(buf, sizeof buf) == 1u);
  CHECK(buf[0] == (uint8_t)'q');
  return 0;
}

/* A read smaller than the buffered bytes serves from the buffer: the
 * second read takes the leftover with no new driver call. */
static int check_small_max_served_from_buffer(void)
{
  const uint8_t ten[] = {'0', '1', '2', '3', '4', '5', '6', '7', '8', '9'};
  uint8_t buf[16];

  reset_all();
  Serial.push(ten, sizeof ten);
  Serial.reset_counts();
  CHECK(r2s_port_read(buf, 4u) == 4u);
  CHECK(buf[0] == (uint8_t)'0' && buf[3] == (uint8_t)'3');
  CHECK(r2s_port_read(buf, sizeof buf) == 6u);
  CHECK(buf[0] == (uint8_t)'4' && buf[5] == (uint8_t)'9');
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(Serial.read_bytes_calls == (10u + TEST_RX_CHUNK - 1u) / TEST_RX_CHUNK);
#endif
  return 0;
}

/* Attaching another stream drops buffered bytes: leftovers from the old
 * stream never leak into the new one. */
static int check_stream_switch_drops_buffered_bytes(void)
{
  const uint8_t old_bytes[] = {'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H'};
  const uint8_t new_bytes[] = {'x', 'y', 'z'};
  uint8_t buf[16];

  reset_all();
  Serial.push(old_bytes, sizeof old_bytes);
  CHECK(r2s_port_read(buf, 4u) == 4u);
  r2s::detail::arduino_port_begin(Serial1, 115200u);
  Serial1.push(new_bytes, sizeof new_bytes);
  CHECK(r2s_port_read(buf, sizeof buf) == 3u);
  CHECK(buf[0] == (uint8_t)'x' && buf[1] == (uint8_t)'y' &&
        buf[2] == (uint8_t)'z');
  return 0;
}

void r2s_conformance_hw_reset(void)
{
  reset_all();
#ifdef R2S_TEST_TX_CAP
  /* Arm the test-only budget at exactly one whole frame: the core must
   * still reserve and send every frame, so the finite tx_free branch the
   * blocking ports never take is exercised here. */
  r2s_test_set_tx_cap(
    r2s_tx_wire_bound((uint16_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD)));
#endif
}

void r2s_conformance_rx_push(uint8_t value)
{
  Serial.push(&value, 1u);
}

uint16_t r2s_conformance_tx_drain(uint8_t *out, uint16_t max)
{
  /* The stub loops TX back into RX, so draining the port reads back what
   * the core sent and clears the line for the next host frame. */
  return r2s_port_read(out, max);
}

void r2s_conformance_tick_advance(uint32_t ms)
{
  set_stub_millis(millis() + ms);
}

void r2s_conformance_tick_near_wrap(void)
{
  set_stub_millis(0xFFFFFF00UL);
}

static int check_handshake_through_the_core(void)
{
  return r2s_conformance_run_handshake();
}

/* A refill that returns 0 ends the read at once with no bytes lost: the
 * stream still holds them for the next call. Buffered builds only, since
 * the byte path never calls readBytes(). */
#ifdef R2S_ARDUINO_RX_BUFFERED
static int check_failed_refill_returns_zero_keeps_bytes(void)
{
  const uint8_t five[] = {'a', 'b', 'c', 'd', 'e'};
  uint8_t buf[16];

  reset_all();
  Serial.push(five, sizeof five);
  Serial.fail_reads = true;
  Serial.reset_counts();
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
  CHECK(Serial.read_bytes_calls == 1u);
  Serial.fail_reads = false;
  CHECK(r2s_port_read(buf, sizeof buf) == 5u);
  CHECK(buf[0] == (uint8_t)'a' && buf[4] == (uint8_t)'e');
  return 0;
}
#endif

int main(void)
{
  CHECK(check_default_port_is_serial() == 0);
  CHECK(check_read_stops_at_empty() == 0);
  CHECK(check_write_goes_to_serial() == 0);
  CHECK(check_short_write_inserts_delimiter_before_next_write() == 0);
  CHECK(check_delimiter_retries_until_it_lands() == 0);
  CHECK(check_tx_free_reports_blocking() == 0);
  CHECK(check_tick_is_the_millis_counter() == 0);
  CHECK(check_tick_wraps_at_2_32() == 0);
  CHECK(check_another_port_is_selectable_without_port_code() == 0);
  CHECK(check_frame_costs_one_chunk_refill() == 0);
  CHECK(check_long_frame_one_byte_at_a_time() == 0);
  CHECK(check_short_refill_still_delivers() == 0);
  CHECK(check_flood_past_chunk_refills_per_chunk() == 0);
  CHECK(check_empty_read_makes_no_driver_call() == 0);
  CHECK(check_zero_length_read_makes_no_call() == 0);
  CHECK(check_small_max_served_from_buffer() == 0);
  CHECK(check_stream_switch_drops_buffered_bytes() == 0);
  CHECK(check_handshake_through_the_core() == 0);
#ifdef R2S_ARDUINO_RX_BUFFERED
  CHECK(check_failed_refill_returns_zero_keeps_bytes() == 0);
#endif
#ifdef R2S_TEST_TX_CAP
  CHECK(check_tx_cap_starts_disarmed() == 0);
  CHECK(check_tx_cap_budgets_writes_per_tick() == 0);
#endif
  printf("arduino port ok\n");
  return 0;
}

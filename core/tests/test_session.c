// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The MCU session through the fake port: boot, a full handshake byte by byte,
 * timeouts, re-announce and the heartbeat counters. */
#include <float.h>
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_actions.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "r2s/r2s_varint.h"
#include "unity.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

static uint8_t wire[WIRE_MAX];

/* The announced table for the one-topic tests: the shape of
 * spec/vectors/frames/topic.yaml, so the TOPIC the core sends carries the
 * vector's payload. */
static const r2s_topic_t one_topic[] = {
  {0x10u, 0x03u, {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u}, "std_msgs/msg/Float32",
    "float"},
};

static const r2s_topic_t two_topics[] = {
  {0x10u,
    0x00u,
    {0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u},
    "std_msgs/msg/Float32",
    "battery"},
  {0x11u,
    0x01u,
    {0x20u, 0x21u, 0x22u, 0x23u, 0x24u, 0x25u, 0x26u, 0x27u},
    "geometry_msgs/msg/Twist",
    "cmd_vel"},
};

#if DBL_MANT_DIG == FLT_MANT_DIG
#define EXPECTED_FEATURES_BASE 0x1Fu
#else
#define EXPECTED_FEATURES_BASE 0x0Fu
#endif
#ifdef R2S_WITH_SERVICES
#define EXPECTED_FEATURES_SVC 0x40u
#else
#define EXPECTED_FEATURES_SVC 0x00u
#endif
#ifdef R2S_WITH_ACTIONS
#define EXPECTED_FEATURES_ACT 0x80u
#else
#define EXPECTED_FEATURES_ACT 0x00u
#endif
#define EXPECTED_FEATURES (EXPECTED_FEATURES_BASE | EXPECTED_FEATURES_SVC | EXPECTED_FEATURES_ACT)

/* The TOPIC payload the one-topic table announces, byte for byte the payload
 * of spec/vectors/frames/topic.yaml. */
static const uint8_t topic_frame_payload[] = {
  0x04u, 0x00u, 0x10u, 0x03u, 0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x14u,
  's', 't', 'd', '_', 'm', 's', 'g', 's', '/', 'm', 's', 'g', '/',
  'F', 'l', 'o', 'a', 't', '3', '2', 0x05u, 'f', 'l', 'o', 'a', 't'
};

static void configure(const r2s_topic_t *topics, uint8_t count)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", topics, count));
  r2s_init();
}

/* Queues bytes one at a time, spinning after each, as a slow link delivers
 * them. */
static void feed_slow(const uint8_t *data, uint16_t len)
{
  for (uint16_t i = 0; i < len; i++) {
    fake_port_queue_rx(&data[i], 1);
    r2s_spin_some();
  }
}

/* Builds a host frame and feeds it byte by byte. */
static void feed_host(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  uint16_t wire_len = r2s_test_frame(wire, topic_id, seq, payload, len);

  feed_slow(wire, wire_len);
}

/* Builds the HELLO payload the configuration announces: the hello vector's
 * shape, with the build's own limits, tick rate and features. */
static uint16_t hello_payload(uint8_t *out, uint32_t token, uint8_t topic_count)
{
  const char *name = "node";
  size_t name_len = strlen(name);
  uint8_t varint[R2S_VARINT_MAX_BYTES];
  uint8_t varint_len = r2s_varint_encode((uint16_t)name_len, varint);
  uint16_t len;

  out[0] = 0x02u;
  out[1] = R2S_PROTOCOL_VERSION;
  out[2] = 0x00u;
  out[3] = (uint8_t)(token & 0xFFu);
  out[4] = (uint8_t)((token >> 8u) & 0xFFu);
  out[5] = (uint8_t)((token >> 16u) & 0xFFu);
  out[6] = (uint8_t)((token >> 24u) & 0xFFu);
  out[7] = (uint8_t)(R2S_MAX_FRAME & 0xFFu);
  out[8] = (uint8_t)((R2S_MAX_FRAME >> 8u) & 0xFFu);
  out[9] = (uint8_t)(R2S_FRAMER_RX_CAPACITY & 0xFFu);
  out[10] = (uint8_t)((R2S_FRAMER_RX_CAPACITY >> 8u) & 0xFFu);
  out[11] = (uint8_t)(R2S_TICK_HZ & 0xFFu);
  out[12] = (uint8_t)((R2S_TICK_HZ >> 8u) & 0xFFu);
  out[13] = (uint8_t)((R2S_TICK_HZ >> 16u) & 0xFFu);
  out[14] = (uint8_t)((R2S_TICK_HZ >> 24u) & 0xFFu);
  out[15] = EXPECTED_FEATURES;
  out[16] = topic_count;
  out[17] = 0u;
  out[18] = 0u;
  out[19] = 0u;
  memcpy(out + 20u, varint, varint_len);
  memcpy(out + 20u + varint_len, name, name_len);
  len = (uint16_t)(20u + varint_len + name_len);
  return len;
}

/* Checks the index-th captured frame against the wire form of its topic, seq
 * and payload, the same comparison the frames conformance test makes. */
static void assert_tx(
  uint16_t index, uint8_t topic_id, uint8_t seq, const uint8_t *payload,
  uint16_t payload_len)
{
  static uint8_t expected[WIRE_MAX];
  char label[64];
  uint16_t encoded_len;
  const uint8_t *encoded;
  uint16_t expected_len = r2s_test_frame(expected, topic_id, seq, payload, payload_len);

  snprintf(label, sizeof label, "tx frame %u", index);
  encoded = fake_port_tx_frame(index, &encoded_len);
  TEST_ASSERT_NOT_NULL_MESSAGE(encoded, label);
  /* The captured frame stops at its delimiter, which the built wire keeps. */
  R2S_ASSERT_BYTES(expected, (uint16_t)(expected_len - 1u), encoded, encoded_len, label);
}

/* covers: SES-1, CTL-2, CTL-7, CTL-8, CTL-10, FRM-9 */
void test_session_boot_sends_hello_and_announces(void)
{
  uint8_t expected[64];
  uint16_t len;

  configure(one_topic, 1);
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  len = hello_payload(expected, 0u, 1);
  assert_tx(0, 0, 0, expected, len);
}

/* covers: SES-1, FRM-14 */
void test_session_boot_flushes_the_line_before_the_hello(void)
{
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 2u];
  uint8_t hello[64];
  uint16_t hello_len;
  uint16_t expected_len;
  uint16_t len;
  const uint8_t *tx;

  configure(one_topic, 1);

  tx = fake_port_tx(&len);
  TEST_ASSERT_EQUAL_HEX8(0x00, tx[0]);
  hello_len = hello_payload(hello, 0u, 1);
  expected[0] = 0x00u;
  expected_len = (uint16_t)(r2s_test_frame(expected + 1u, 0, 0, hello, hello_len) + 1u);
  R2S_ASSERT_BYTES(expected, expected_len, tx, fake_port_tx_len(), "flush then the boot HELLO");
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: SES-5, SES-3, SES-1, FRM-14 */
void test_session_later_hellos_carry_no_flush(void)
{
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t user[] = {0x00u};
  uint8_t hello[64];
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 2u];
  uint16_t hello_len;
  uint16_t wire_len;
  uint16_t len;
  const uint8_t *tx;

  configure(one_topic, 1);
  hello_len = hello_payload(hello, 0u, 1);

  /* The flush belongs to the boot, the only moment a partial frame can be
   * on the line: the 1 s repeat carries its frame and nothing before it. */
  fake_port_tx_clear();
  fake_port_advance(1000);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  wire_len = r2s_test_frame(expected, 0, 1, hello, hello_len);
  tx = fake_port_tx(&len);
  R2S_ASSERT_BYTES(expected, wire_len, tx, len, "the repeat HELLO alone");

  /* The answer to HELLO_REQ is a frame alone in the same way. */
  fake_port_tx_clear();
  feed_host(0, 0, hello_req, sizeof hello_req);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  wire_len = r2s_test_frame(expected, 0, 2, hello, hello_len);
  tx = fake_port_tx(&len);
  R2S_ASSERT_BYTES(expected, wire_len, tx, len, "the solicited HELLO alone");

  /* So is the rate-limited answer to any other host frame (SES-3). */
  fake_port_tx_clear();
  fake_port_advance(100);
  feed_host(16, 0, user, sizeof user);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  wire_len = r2s_test_frame(expected, 0, 3, hello, hello_len);
  tx = fake_port_tx(&len);
  R2S_ASSERT_BYTES(expected, wire_len, tx, len, "the nack HELLO alone");
}

/* covers: CTL-16 */
void test_session_names_of_128_bytes_or_more_travel_whole(void)
{
  static char big_node[201];
  static char big_type[201];
  static char big_topic[201];
  static uint8_t expected[560];
  static r2s_topic_t big[1];
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
  size_t n = 0;
  uint16_t hello_len;
  uint16_t topic_len;

  memset(big_node, 'n', sizeof big_node - 1u);
  memset(big_type, 't', sizeof big_type - 1u);
  memset(big_topic, 'p', sizeof big_topic - 1u);
  big[0].topic_id = 0x10u;
  big[0].flags = 0x02u;
  memcpy(big[0].type_hash, hash, sizeof hash);
  big[0].type_name = big_type;
  big[0].topic_name = big_topic;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure(big_node, big, 1));
  r2s_init();

  /* The HELLO carries the 200-byte name behind a two-byte varint. */
  expected[n++] = 0x02u;
  expected[n++] = R2S_PROTOCOL_VERSION;
  expected[n++] = 0x00u;
  expected[n++] = 0x00u;
  expected[n++] = 0x00u;
  expected[n++] = 0x00u;
  expected[n++] = 0x00u;
  expected[n++] = (uint8_t)(R2S_MAX_FRAME & 0xFFu);
  expected[n++] = (uint8_t)((R2S_MAX_FRAME >> 8u) & 0xFFu);
  expected[n++] = (uint8_t)(R2S_FRAMER_RX_CAPACITY & 0xFFu);
  expected[n++] = (uint8_t)((R2S_FRAMER_RX_CAPACITY >> 8u) & 0xFFu);
  expected[n++] = (uint8_t)(R2S_TICK_HZ & 0xFFu);
  expected[n++] = (uint8_t)((R2S_TICK_HZ >> 8u) & 0xFFu);
  expected[n++] = (uint8_t)((R2S_TICK_HZ >> 16u) & 0xFFu);
  expected[n++] = (uint8_t)((R2S_TICK_HZ >> 24u) & 0xFFu);
  expected[n++] = EXPECTED_FEATURES;
  expected[n++] = 0x01u;
  expected[n++] = 0x00u;
  expected[n++] = 0x00u;
  expected[n++] = 0x00u;
  n += r2s_varint_encode(200u, expected + n);
  memcpy(expected + n, big_node, 200u);
  n += 200u;
  hello_len = (uint16_t)n;
  assert_tx(0, 0, 0, expected, hello_len);

  /* The TOPIC carries both 200-byte names the same way. */
  feed_host(0, 0, hello_req, sizeof hello_req);
  n = 0;
  expected[n++] = 0x04u;
  expected[n++] = 0x00u;
  expected[n++] = 0x10u;
  expected[n++] = 0x02u;
  memcpy(expected + n, hash, sizeof hash);
  n += sizeof hash;
  n += r2s_varint_encode(200u, expected + n);
  memcpy(expected + n, big_type, 200u);
  n += 200u;
  n += r2s_varint_encode(200u, expected + n);
  memcpy(expected + n, big_topic, 200u);
  n += 200u;
  topic_len = (uint16_t)n;
  feed_host(0, 1, topic_req, sizeof topic_req);
  assert_tx(2, 0, 2, expected, topic_len);
}

/* covers: SES-2, SES-6, SES-9, CTL-4 */
void test_session_a_full_handshake_reaches_connected(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t topic_status[] = {0x05u, 0x10u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  uint8_t expected[64];
  uint16_t len;
  const uint8_t heartbeat[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};

  configure(one_topic, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  len = hello_payload(expected, 0u, 1);
  assert_tx(1, 0, 1, expected, len);

  feed_host(0, 1, topic_req, sizeof topic_req);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(2, 0, 2, topic_frame_payload, sizeof topic_frame_payload);

  feed_host(0, 2, topic_status, sizeof topic_status);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());

  feed_host(0, 3, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());

  fake_port_advance(500);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(3, 4, 0, heartbeat, sizeof heartbeat);
}

/* covers: SES-2 */
void test_session_a_topic_status_rejecting_one_topic_still_connects(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x01u};
  const uint8_t ok[] = {0x05u, 0x10u, 0x00u};
  const uint8_t mismatch[] = {0x05u, 0x11u, 0x02u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  configure(two_topics, 2);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, topic_req, sizeof topic_req);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  /* Index, ID, flags, hash and names of the second table entry. */
  {
    const uint8_t announced[] = {0x04u, 0x01u, 0x11u, 0x01u, 0x20u, 0x21u, 0x22u, 0x23u, 0x24u,
      0x25u, 0x26u, 0x27u, 0x17u, 'g', 'e', 'o', 'm', 'e',
      't', 'r', 'y', '_', 'm', 's', 'g', 's', '/',
      'm', 's', 'g', '/', 'T', 'w', 'i', 's', 't',
      0x07u, 'c', 'm', 'd', '_', 'v', 'e', 'l'};
    assert_tx(2, 0, 2, announced, sizeof announced);
  }
  /* The rejection is stored for the codec to gate its publish on; the
   * handshake itself completes. */
  feed_host(0, 2, ok, sizeof ok);
  feed_host(0, 3, mismatch, sizeof mismatch);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  feed_host(0, 4, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
}

/* covers: SES-7, SES-8 */
void test_session_a_link_timeout_returns_to_announcing(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  uint8_t expected[64];
  uint16_t len;

  /* Near the wraparound, so the elapsed time stays an unsigned difference. */
  fake_port_set_tick(0xFFFFFC00u);
  configure(one_topic, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());

  fake_port_advance(1999);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  /* One heartbeat went out while the link was still alive. */
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  {
    const uint8_t heartbeat[] = {0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
    assert_tx(2, 4, 0, heartbeat, sizeof heartbeat);
  }

  fake_port_advance(1);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());

  /* Silence again, so the announce repeats every second. */
  fake_port_advance(999);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  fake_port_advance(1);
  r2s_spin_some();
  len = hello_payload(expected, 1u, 1);
  /* The READY reset the counters, so the re-announce answers from 0. */
  assert_tx(3, 0, 0, expected, len);
}

/* covers: SES-10 */
void test_session_hello_carries_no_token_until_ready_assigns_one(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t zero_ready[] = {0x06u, 0x00u, 0x00u, 0x00u, 0x00u};
  const uint8_t ready[] = {0x06u, 0xA5u, 0xA5u, 0xA5u, 0xA5u};
  uint8_t expected[64];
  uint16_t len;

  configure(one_topic, 1);
  TEST_ASSERT_EQUAL_HEX32(0u, r2s_session_token());
  len = hello_payload(expected, 0u, 1);
  assert_tx(0, 0, 0, expected, len);
  /* A zero token is refused: the link stays down and the HELLO keeps
   * carrying no token. */
  feed_host(0, 0, zero_ready, sizeof zero_ready);
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_HEX32(0u, r2s_session_token());
  feed_host(0, 1, hello_req, sizeof hello_req);
  assert_tx(1, 0, 1, expected, len);
  /* The assigned token is stored in RAM and echoed from then on, across a
   * re-announce that is not a boot. */
  feed_host(0, 2, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  TEST_ASSERT_EQUAL_HEX32(0xA5A5A5A5u, r2s_session_token());
  len = hello_payload(expected, 0xA5A5A5A5u, 1);
  feed_host(0, 3, hello_req, sizeof hello_req);
  assert_tx(2, 0, 0, expected, len);
  /* A boot clears the RAM again: the next HELLO carries no token. */
  r2s_init();
  len = hello_payload(expected, 0u, 1);
  assert_tx(3, 0, 0, expected, len);
}

/* covers: SES-3, HB-1 */
void test_session_announcing_answers_other_frames_with_a_rate_limited_hello(void)
{
  const uint8_t user[] = {0x00u};
  const uint8_t ping[] = {0x01u, 0x2au};
  uint8_t expected[64];
  uint16_t len;

  configure(one_topic, 1);
  len = hello_payload(expected, 0u, 1);

  feed_host(16, 0, user, sizeof user);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 0, 1, expected, len);

  /* Three more at once: the 100 ms rate limit holds the reply. */
  feed_host(16, 1, user, sizeof user);
  feed_host(1, 0, ping, sizeof ping);
  feed_host(4, 0, NULL, 0);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());

  fake_port_advance(100);
  feed_host(1, 1, ping, sizeof ping);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(2, 0, 2, expected, len);
  TEST_ASSERT_EQUAL_UINT16(5, r2s_framer_counters()->rx_frames);
  TEST_ASSERT_EQUAL_UINT16(0, r2s_framer_counters()->dropped_frames);
}

/* covers: SES-3 */
void test_session_later_channels_answer_hello_while_announcing(void)
{
  const uint8_t log_line[] = {0x14u};

  configure(one_topic, 1);
  feed_host(2, 0, log_line, sizeof log_line);

  /* The boot HELLO and the rate-limited answer; the frame is accepted, so
   * no refusal is counted. */
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT16(0, r2s_framer_counters()->dropped_frames);
}

/* covers: SYS-4 */
void test_session_a_reserved_channel_is_ignored_without_a_reply_or_a_count(void)
{
  const r2s_framer_counters_t *count;

  configure(one_topic, 1);
  /* The shape of spec/vectors/frames/reserved_channel.yaml. */
  feed_host(9, 0, NULL, 0);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(1, count->rx_frames);
  TEST_ASSERT_EQUAL_UINT16(0, count->dropped_frames);
}

/* covers: SES-5 */
void test_session_announcing_repeats_hello_every_second_without_host_traffic(void)
{
  uint8_t expected[64];
  uint16_t len;

  configure(one_topic, 1);
  len = hello_payload(expected, 0u, 1);

  fake_port_advance(999);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());

  fake_port_advance(1);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 0, 1, expected, len);
}

/* covers: SYS-5, CTL-14, CTL-16, SES-10, ERR-1, ERR-2, ERR-6 */
void test_session_malformed_control_frames_are_refused(void)
{
  const uint8_t ready_extra[] = {0x06u, 0x00u};
  const uint8_t ready_zero[] = {0x06u, 0x00u, 0x00u, 0x00u, 0x00u};
  const uint8_t topic_req_far[] = {0x03u, 0x05u};
  const uint8_t unknown_opcode[] = {0x09u};
  const uint8_t hello_req_long[] = {0x01u, 0x01u, 0x02u};
  const uint8_t heartbeat_full[] = {0x00u};
  const uint8_t status_bad[] = {0x05u, 0x10u, 0x07u};
  const uint8_t status_unknown[] = {0x05u, 0x12u, 0x00u};
  const uint8_t topic_req_short[] = {0x03u};
  const uint8_t status_short[] = {0x05u, 0x10u};
  /* code 2, the unknown 0x12 id, one occurrence, no field. */
  const uint8_t report[] = {0x02u, 0x12u, 0x01u, 0x00u, 0xFFu};
  static uint8_t expected[64];
  uint16_t expected_len = r2s_test_frame(expected, 5u, 0, report, sizeof report);
  uint16_t encoded_len;
  const uint8_t *encoded;

  configure(one_topic, 1);
  feed_host(0, 0, ready_extra, sizeof ready_extra);
  feed_host(0, 1, topic_req_far, sizeof topic_req_far);
  feed_host(0, 2, NULL, 0);
  feed_host(0, 3, unknown_opcode, sizeof unknown_opcode);
  feed_host(0, 4, hello_req_long, sizeof hello_req_long);
  feed_host(4, 0, heartbeat_full, sizeof heartbeat_full);
  feed_host(0, 5, status_bad, sizeof status_bad);
  feed_host(0, 6, status_unknown, sizeof status_unknown);
  feed_host(0, 7, ready_zero, sizeof ready_zero);
  feed_host(0, 8, topic_req_short, sizeof topic_req_short);
  feed_host(0, 9, status_short, sizeof status_short);

  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  /* The boot HELLO plus the error report the unknown status id sends. */
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  encoded = fake_port_tx_frame(1, &encoded_len);
  TEST_ASSERT_NOT_NULL(encoded);
  R2S_ASSERT_BYTES(expected, (uint16_t)(expected_len - 1u), encoded, encoded_len, "error report");
  TEST_ASSERT_EQUAL_UINT16(11, r2s_framer_counters()->dropped_frames);
}

/* covers: FRM-4, FRM-5, SES-11 */
void test_session_sequence_numbers_increment_and_restart_after_each_handshake(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t status[] = {0x05u, 0x10u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t heartbeat[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
  const uint8_t heartbeat_next[] = {0x06u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
  uint8_t expected[64];
  uint16_t len;

  configure(one_topic, 1);
  len = hello_payload(expected, 0u, 1);
  assert_tx(0, 0, 0, expected, len);

  feed_host(0, 0, hello_req, sizeof hello_req);
  assert_tx(1, 0, 1, expected, len);

  feed_host(0, 1, topic_req, sizeof topic_req);
  assert_tx(2, 0, 2, topic_frame_payload, sizeof topic_frame_payload);

  feed_host(0, 2, status, sizeof status);
  feed_host(0, 3, ready, sizeof ready);

  fake_port_advance(500);
  r2s_spin_some();
  assert_tx(3, 4, 0, heartbeat, sizeof heartbeat);
  fake_port_advance(500);
  r2s_spin_some();
  assert_tx(4, 4, 1, heartbeat, sizeof heartbeat);

  /* The first READY already reset the counters, so the re-announce answers
   * from 0; the second READY resets them again. */
  fake_port_advance(2000);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  len = hello_payload(expected, 1u, 1);
  feed_host(0, 4, hello_req, sizeof hello_req);
  assert_tx(5, 0, 0, expected, len);
  feed_host(0, 5, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  fake_port_advance(500);
  r2s_spin_some();
  assert_tx(6, 4, 0, heartbeat_next, sizeof heartbeat_next);
}

/* READY is the only way out of ANNOUNCING; the publish gate reads
 * r2s_connected() once the codec lands it. */
void test_session_announcing_holds_until_ready(void)
{
  const uint8_t topic_req[] = {0x03u, 0x00u};

  configure(one_topic, 1);
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  feed_host(0, 0, topic_req, sizeof topic_req);
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
}

/* A sequence gap is accepted, not dropped, and leaves the link alone. */
void test_session_user_frames_with_a_sequence_gap_do_not_disturb_the_link(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t status[] = {0x05u, 0x10u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t user[] = {0x00u};
  const r2s_framer_counters_t *count;

  configure(one_topic, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, status, sizeof status);
  feed_host(0, 2, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());

  /* The gap is accepted, not dropped: gap counters have no reporting
   * channel in this spec version, so none is kept. */
  feed_host(16, 0, user, sizeof user);
  feed_host(16, 1, user, sizeof user);
  feed_host(16, 5, user, sizeof user);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(6, count->rx_frames);
  TEST_ASSERT_EQUAL_UINT16(0, count->dropped_frames);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
}

/* covers: HB-2, HB-3 */
void test_session_the_heartbeat_carries_every_counter(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t bad[] = {0x01u, 0x02u, 0x03u};
  const uint8_t heartbeat[] = {0x02u, 0x00u, 0x01u, 0x00u, 0x00u, 0x00u, 0x01u, 0x00u};
  uint16_t len;

  configure(one_topic, 1);
  len = r2s_test_frame_bad_crc(wire, 16, 0, bad, sizeof bad);
  feed_slow(wire, len);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());

  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, ready, sizeof ready);
  fake_port_advance(500);
  r2s_spin_some();
  /* Two frames accepted, one dropped for its CRC and counted twice. */
  assert_tx(2, 4, 0, heartbeat, sizeof heartbeat);
}

/* covers: CTL-15, FRM-3 */
void test_session_a_spin_answers_every_queued_frame_and_ignores_user_topics(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t status[] = {0x05u, 0x10u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t user[] = {0x00u};
  uint8_t expected[64];
  uint16_t len;
  uint16_t first;
  uint16_t second;

  configure(one_topic, 1);
  len = hello_payload(expected, 0u, 1);

  first = r2s_test_frame(wire, 0, 0, hello_req, sizeof hello_req);
  fake_port_queue_rx(wire, first);
  second = r2s_test_frame(wire, 0, 1, topic_req, sizeof topic_req);
  fake_port_queue_rx(wire, second);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(1, 0, 1, expected, len);
  assert_tx(2, 0, 2, topic_frame_payload, sizeof topic_frame_payload);

  feed_host(0, 2, status, sizeof status);
  feed_host(0, 3, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());

  /* A user topic has no consumer yet; it is accepted and ignored. */
  feed_host(16, 0, user, sizeof user);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
}

/* A configuration the handshake cannot announce fails precisely. */
void test_session_an_unannounceable_configuration_is_refused(void)
{
  static char far_name[65537];
  r2s_topic_t far[17];
  uint8_t topic_count = 17;

  memset(far_name, 'a', sizeof far_name);
  far_name[sizeof far_name - 1u] = '\0';
  for (uint8_t i = 0; i < topic_count; i++) {
    far[i] = one_topic[0];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("node", far, topic_count));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure(NULL, one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("node", NULL, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure(far_name, one_topic, 1));

  /* The refusals changed nothing: a valid table still configures. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
}

/* Flags past the count read as zero instead of dereferencing past the table. */
void test_session_flags_past_the_count_are_zero(void)
{
  configure(one_topic, 1);
  TEST_ASSERT_EQUAL_UINT8(0x03u, r2s_session_topic_flags(0u));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_topic_flags(1u));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_topic_flags(0xFFu));
}

/* Every other accessor ignores an index at or past the count the same way:
 * past-count reads carry the reset value, and past-count writes change
 * nothing the bound indexes observe. */
void test_session_topic_accessors_ignore_an_index_past_the_count(void)
{
  const uint8_t ok[] = {0x05u, 0x10u, 0x00u};

  configure(one_topic, 1);
  feed_host(0, 0, ok, sizeof ok);
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_topic_status(0u));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_session_topic_status(1u));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_session_topic_status(0xFFu));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_tx_seq(1u));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_tx_seq(0xFFu));
  TEST_ASSERT_EQUAL_UINT16(0u, r2s_session_rx_lost(1u));
  TEST_ASSERT_EQUAL_UINT16(0u, r2s_session_rx_lost(0xFFu));
  TEST_ASSERT_EQUAL_UINT16(0u, r2s_session_note_rx_seq(1u, 10u));
  TEST_ASSERT_EQUAL_UINT16(0u, r2s_session_note_rx_seq(0xFFu, 10u));
  r2s_session_advance_tx_seq(1u);
  r2s_session_advance_tx_seq(0xFFu);
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_tx_seq(1u));
  TEST_ASSERT_EQUAL_UINT16(0u, r2s_session_rx_lost(1u));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_tx_seq(0u));
  TEST_ASSERT_EQUAL_UINT16(0u, r2s_session_rx_lost(0u));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_topic_status(0u));
}

/* A bind the topic table refuses leaves the announced table unchanged,
 * whatever the refusal names: a reserved id, an id repeated in the same
 * direction or a reserved flag bit. */
void test_session_bind_refuses_a_reserved_id_a_duplicate_and_flag_bits(void)
{
  static const r2s_topic_t reserved_id[] = {
    {0x0Fu, 0x00u, {0u}, "t", "n"},
  };
  static const r2s_topic_t dup[] = {
    {0x10u, 0x00u, {0u}, "t", "a"},
    {0x10u, 0x00u, {0u}, "t", "b"},
  };
  static const r2s_topic_t bad_flags[] = {
    {0x10u, 0x80u, {0u}, "t", "n"},
  };

  configure(one_topic, 1);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("other", reserved_id, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("other", dup, 2u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("other", bad_flags, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure_ram("other", reserved_id, 1u));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_find_topic(0x10u));
  TEST_ASSERT_EQUAL_UINT8(0x03u, r2s_session_topic_flags(0u));
}

/* A RAM table announces exactly what it configures, like a flash table. */
void test_session_a_ram_table_announces_what_it_configures(void)
{
  const uint8_t topic_req[] = {0x03u, 0x00u};
  uint8_t expected[64];
  uint16_t len;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure_ram("node", one_topic, 1));
  r2s_init();
  len = hello_payload(expected, 0u, 1);
  assert_tx(0, 0, 0, expected, len);
  feed_host(0, 1, topic_req, sizeof topic_req);
  assert_tx(1, 0, 1, topic_frame_payload, sizeof topic_frame_payload);
}

/* A refused configure leaves the announced name and topics unchanged. */
void test_session_a_refused_configuration_changes_nothing(void)
{
  static r2s_topic_t big[R2S_SESSION_MAX_TOPICS + 1u];
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  uint8_t expected[64];
  uint16_t len;
  uint8_t i;

  for (i = 0u; i < R2S_SESSION_MAX_TOPICS + 1u; i++) {
    big[i].topic_id = i;
    big[i].type_name = "t";
    big[i].topic_name = "n";
  }
  configure(one_topic, 1u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
    r2s_session_configure("other", big, R2S_SESSION_MAX_TOPICS + 1u));
  /* The next HELLO still carries the configured name and one topic, and
   * index 0 still resolves the configured entry. */
  len = hello_payload(expected, 0u, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  assert_tx(1, 0, 1, expected, len);
  feed_host(0, 1, topic_req, sizeof topic_req);
  assert_tx(2, 0, 2, topic_frame_payload, sizeof topic_frame_payload);
}

/* A topic name beyond the varint range is refused with nothing announced
 * anew: the previous name and table survive. */
void test_session_a_huge_topic_name_changes_nothing(void)
{
  static char huge_name[65537];
  static const r2s_topic_t huge_table[] = {
    {0x10u, 0x00u, {0u}, "std_msgs/msg/Float32", huge_name},
  };
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  uint8_t expected[64];
  uint16_t len;

  memset(huge_name, 'n', sizeof huge_name - 1u);
  huge_name[sizeof huge_name - 1u] = '\0';
  configure(one_topic, 1u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("other", huge_table, 1u));
  len = hello_payload(expected, 0u, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  assert_tx(1, 0, 1, expected, len);
  feed_host(0, 1, topic_req, sizeof topic_req);
  assert_tx(2, 0, 2, topic_frame_payload, sizeof topic_frame_payload);
}

void test_session_without_a_configuration_announces_no_name_and_no_topics(void)
{
  uint8_t expected[64];

  r2s_init();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  hello_payload(expected, 0u, 0);
  expected[20] = 0x00u;
  assert_tx(0, 0, 0, expected, 21u);
}

/* A configuration without topics is valid: the node announces its name and
 * an empty table, and a null table with topics is not. */
void test_session_a_configuration_without_topics_is_accepted(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", NULL, 0u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("node", NULL, 1u));
}

/* A name that fits the varint but not the hello frame is refused. */
void test_session_a_name_that_does_not_fit_the_hello_frame_is_refused(void)
{
  static char long_name[601];

  memset(long_name, 'b', sizeof long_name - 1u);
  long_name[sizeof long_name - 1u] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure(long_name, one_topic, 1));
}

/* A topic without names, or one whose announcement does not fit a frame, is
 * refused. */
void test_session_a_nameless_or_oversized_topic_is_refused(void)
{
  static const r2s_topic_t no_type[] = {
    {0x10u, 0x03u, {0u}, NULL, "float"},
  };
  static const r2s_topic_t no_name[] = {
    {0x10u, 0x03u, {0u}, "std_msgs/msg/Float32", NULL},
  };
  static char big_type[301];
  static char big_topic[301];
  static r2s_topic_t big[1];

  memset(big_type, 't', sizeof big_type - 1u);
  big_type[sizeof big_type - 1u] = '\0';
  memset(big_topic, 'n', sizeof big_topic - 1u);
  big_topic[sizeof big_topic - 1u] = '\0';
  big[0] = one_topic[0];
  big[0].type_name = big_type;
  big[0].topic_name = big_topic;
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("node", no_type, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("node", no_name, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure("node", big, 1));
}

/* A frame that finds no space is not started: the boot hello, a topic and
 * the heartbeat all wait for room instead of sending half a frame. */
void test_session_frames_wait_for_space_instead_of_sending_half(void)
{
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  configure(one_topic, 1);
  fake_port_tx_clear();
  fake_port_set_tx_free(9u);
  r2s_init();
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, topic_req, sizeof topic_req);
  fake_port_tx_clear();
  fake_port_set_tx_free(9u);
  feed_host(0, 2, topic_req, sizeof topic_req);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
  feed_host(0, 3, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  fake_port_tx_clear();
  fake_port_set_tx_free(9u);
  fake_port_advance(500);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
}

/* A topic request past the table, and a status the table does not know, are
 * refused without a reply. */
void test_session_unknown_topic_requests_are_refused(void)
{
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t bad_req[] = {0x03u, 0x05u};
  const uint8_t bad_status[] = {0x05u, 0x10u, 0x09u};
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  configure(one_topic, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, bad_req, sizeof bad_req);
  feed_host(0, 2, bad_status, sizeof bad_status);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(drops_before + 2u), r2s_framer_counters()->dropped_frames);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
}

/* Once connected, a repeated ready, a heartbeat and a later channel's frame
 * are accepted and ignored: the link is already up. PINGs are answered on
 * the time channel (see test_time), so the later channel here is the log one. */
void test_session_connected_ignores_redundant_and_later_frames(void)
{
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t log_line[] = {0x14u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  configure(one_topic, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  fake_port_tx_clear();
  feed_host(0, 2, ready, sizeof ready);
  feed_host(4, 0, NULL, 0);
  feed_host(2, 0, log_line, sizeof log_line);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* A spin serves at most R2S_SPIN_MAX_FRAMES frames, leaving the rest queued
 * for the next one. */
void test_session_a_spin_serves_at_most_eight_frames(void)
{
  static uint8_t queued[WIRE_MAX];
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t ready[] = {0x06u};
  uint16_t before;
  uint8_t user[] = {0x00u};
  uint16_t i;

  configure(one_topic, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, ready, sizeof ready);
  before = r2s_framer_counters()->rx_frames;
  for (i = 0u; i < 10u; i++) {
    uint16_t wire_len = r2s_test_frame(queued, 16, (uint8_t)i, user, sizeof user);

    fake_port_queue_rx(queued, wire_len);
  }
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(before + 8u), r2s_framer_counters()->rx_frames);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(before + 10u), r2s_framer_counters()->rx_frames);
}

/* covers: SES-2 */
void test_session_a_spin_answers_at_most_the_tx_budget(void)
{
  static uint8_t queued[WIRE_MAX];
  const uint8_t topic_req[] = {0x03u, 0x00u};
  uint16_t total = 0u;
  uint16_t spins = 0u;
  uint16_t i;

  configure(one_topic, 1);
  fake_port_tx_clear();
  for (i = 0u; i < 100u; i++) {
    uint16_t wire_len = r2s_test_frame(queued, 0, (uint8_t)i, topic_req, sizeof topic_req);

    fake_port_queue_rx(queued, wire_len);
  }
  r2s_spin_some();
  total = fake_port_tx_frame_count();
  TEST_ASSERT_LESS_OR_EQUAL_UINT16(R2S_SPIN_MAX_TX, total);
  /* Later spins drain what the first spin left queued. */
  while (total < 100u && spins < 100u / R2S_SPIN_MAX_TX + 2u) {
    uint16_t before = total;

    fake_port_tx_clear();
    r2s_spin_some();
    total = (uint16_t)(total + fake_port_tx_frame_count());
    TEST_ASSERT_LESS_OR_EQUAL_UINT16(R2S_SPIN_MAX_TX, (uint16_t)(total - before));
    spins++;
  }
  TEST_ASSERT_EQUAL_UINT16(100u, total);
}

/* covers: SES-9 */
void test_session_heartbeat_waits_for_the_next_spin_past_the_budget(void)
{
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t topic_status[] = {0x05u, 0x10u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t heartbeat[] = {0x06u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
  static uint8_t queued[WIRE_MAX];
  uint16_t i;

  configure(one_topic, 1);
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, topic_req, sizeof topic_req);
  feed_host(0, 2, topic_status, sizeof topic_status);
  feed_host(0, 3, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  /* The heartbeat comes due together with two answers. */
  fake_port_advance(500);
  fake_port_tx_clear();
  for (i = 0u; i < 2u; i++) {
    uint16_t wire_len = r2s_test_frame(queued, 0, (uint8_t)(4u + i), topic_req,
      sizeof topic_req);

    fake_port_queue_rx(queued, wire_len);
  }
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  /* The beat keeps its stamp and goes out on the next spin. */
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(2, 4, 0, heartbeat, sizeof heartbeat);
}

/* covers: ERR-2, ERR-6 */
void test_session_busy_error_report_waits_for_the_next_spin_past_the_budget(void)
{
  const uint8_t status_unknown[] = {0x05u, 0x12u, 0x00u};
  /* code 2, the unknown 0x12 id, one occurrence, no field. */
  const uint8_t report[] = {0x02u, 0x12u, 0x01u, 0x00u, 0xFFu};
  static uint8_t queued[WIRE_MAX];
  uint16_t i;

  configure(one_topic, 1);
  fake_port_tx_clear();
  for (i = 0u; i < 3u; i++) {
    uint16_t wire_len = r2s_test_frame(queued, 0, (uint8_t)i, status_unknown,
      sizeof status_unknown);

    fake_port_queue_rx(queued, wire_len);
  }
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 5, 0, report, sizeof report);
  assert_tx(1, 5, 1, report, sizeof report);
  /* The third refusal stays queued while its report waits. */
  TEST_ASSERT_EQUAL_UINT16(2, r2s_framer_counters()->dropped_frames);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT16(3, r2s_framer_counters()->dropped_frames);
  assert_tx(2, 5, 2, report, sizeof report);
}

/* Without the C++ layer the weak upcalls refuse: the goal is rejected while
 * idle, and the cancel of an accepted goal is rejected while executing. */
void test_session_actions_without_layer_refuse_goal_and_cancel(void)
{
  /* GOAL rel 0, goal 0, action 0, order 5. CANCEL rel 1, goal 0. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t ack_goal[] = {0x08u, 0x00u};
  const uint8_t ack_filler[] = {0x08u, 0x01u};
  const uint8_t rejected_goal[] = {0x05u, 0x00u, 0x00u, 0x01u};
  const uint8_t ack_cancel[] = {0x08u, 0x01u};
  const uint8_t rejected_cancel[] = {0x07u, 0x02u, 0x00u, 0x01u};
  const uint8_t hello_req[] = {0x01u, 0x01u};
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t topic_status[] = {0x05u, 0x10u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t query[] = {0x01u, 0x00u};
  const uint8_t declare_ok[] = {0x03u, 0x00u, 0x00u, 0x00u};
  static const r2s_action_t one_action[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci",
      "spin"},
  };

  configure(one_topic, 1);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, topic_req, sizeof topic_req);
  feed_host(0, 2, topic_status, sizeof topic_status);
  feed_host(8, 0, query, sizeof query);
  feed_host(8, 1, declare_ok, sizeof declare_ok);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_OK, r2s_actions_status(0));
  feed_host(0, 3, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  fake_port_tx_clear();
  feed_host(8, 2, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, ack_goal, sizeof ack_goal);
  assert_tx(1, 8, 1, rejected_goal, sizeof rejected_goal);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  feed_host(6, 0, ack_goal, sizeof ack_goal);
  feed_host(6, 1, ack_filler, sizeof ack_filler);
  fake_port_tx_clear();
  feed_host(8, 3, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 1, ack_cancel, sizeof ack_cancel);
  assert_tx(1, 8, 3, rejected_cancel, sizeof rejected_cancel);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: SES-1 */
void test_session_a_name_at_the_hello_bound_binds(void)
{
  static char name[487];
  static const r2s_topic_t none[] = {
    {0x10u, 0x00u, {0u}, "t", "n"},
  };

  /* 20 fixed bytes, a two-byte varint and 486 name bytes: 508. */
  memset(name, 'n', 486);
  name[486] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure(name, none, 1));
  r2s_init();
  TEST_ASSERT_EQUAL_UINT8(1, r2s_topic_count());
}

/* covers: SES-1 */
void test_session_a_name_past_the_hello_bound_is_refused(void)
{
  static char name[488];
  static const r2s_topic_t none[] = {
    {0x10u, 0x00u, {0u}, "t", "n"},
  };
  const r2s_framer_counters_t *count;

  /* 509 bytes of HELLO payload: the bind refuses and counts nothing. */
  memset(name, 'n', 487);
  name[487] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_session_configure(name, none, 1));
  r2s_init();
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(0, count->dropped_frames);
}

/* covers: SES-11 */
void test_session_per_topic_seqs_restart_after_each_handshake(void)
{
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  configure(one_topic, 1);
  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  r2s_session_advance_tx_seq(0);
  /* The link drops back to ANNOUNCING: the re-announce restarts the seq. */
  fake_port_advance(2000);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_UINT8(0, r2s_session_tx_seq(0));
  /* Dirtied past the announce, the re-connect restarts it again. */
  r2s_session_advance_tx_seq(0);
  feed_host(0, 1, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  TEST_ASSERT_EQUAL_UINT8(0, r2s_session_tx_seq(0));
}

/* covers: FRM-15 */
void test_session_rx_lost_survives_a_handshake(void)
{
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  configure(one_topic, 1);
  /* Two gaps leave 355 lost on topic 0, nonzero in both bytes. */
  r2s_session_note_rx_seq(0, 200);
  r2s_session_note_rx_seq(0, 100);
  TEST_ASSERT_EQUAL_UINT16(355, r2s_session_rx_lost(0));
  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(355, r2s_session_rx_lost(0));
}

/* covers: CTL-14 */
void test_session_a_topic_request_at_the_count_is_refused(void)
{
  const uint8_t req[] = {0x03u, 0x01u};
  const r2s_framer_counters_t *count;

  configure(one_topic, 1);
  feed_host(0, 0, req, sizeof req);
  /* Past the one announced topic: refused and counted, never declared. */
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(1, count->dropped_frames);
}

/* covers: CTL-16 */
void test_session_a_full_verdict_is_stored_silently(void)
{
  const uint8_t status[] = {0x05u, 0x10u, 0x03u};
  const r2s_framer_counters_t *count;

  configure(one_topic, 1);
  feed_host(0, 0, status, sizeof status);
  /* A verdict of 3 still stores: nothing is refused or sent. */
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(0, count->dropped_frames);
}

/* covers: SES-3 */
void test_session_announcing_answers_a_quiet_link_once(void)
{
  const uint8_t empty[1] = {0u};

  configure(one_topic, 1);
  /* Past the 100 ms nack wait, one empty heartbeat earns one HELLO. */
  fake_port_advance(100);
  feed_host(4, 0, empty, 0);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
}

/* covers: SES-3 */
void test_session_announcing_answers_a_stale_ack_with_hello(void)
{
  const uint8_t ack[] = {0x03u, 0x00u};

  configure(one_topic, 1);
  /* Past the 100 ms nack wait, a params ack nobody sent earns one HELLO. */
  fake_port_advance(100);
  feed_host(6, 0, ack, sizeof ack);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
}

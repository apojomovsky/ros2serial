// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The re-handshake: every per-handshake counter restarts through the one
 * reset, in every feature build. */
#include <float.h>
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "r2s/r2s_varint.h"
#include "unity.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

#if DBL_MANT_DIG == FLT_MANT_DIG
#define REHANDSHAKE_FEATURES_BASE 0x10u
#else
#define REHANDSHAKE_FEATURES_BASE 0x00u
#endif
#ifdef R2S_WITH_LOG
#define REHANDSHAKE_FEATURES_LOG 0x02u
#else
#define REHANDSHAKE_FEATURES_LOG 0x00u
#endif
#ifdef R2S_WITH_TIME
#define REHANDSHAKE_FEATURES_TIME 0x01u
#else
#define REHANDSHAKE_FEATURES_TIME 0x00u
#endif
#ifdef R2S_WITH_PARAMS
#define REHANDSHAKE_FEATURES_PARAMS 0x0Cu
#else
#define REHANDSHAKE_FEATURES_PARAMS 0x00u
#endif
#ifdef R2S_WITH_SERVICES
#define REHANDSHAKE_FEATURES_SERVICES 0x48u
#else
#define REHANDSHAKE_FEATURES_SERVICES 0x00u
#endif
#ifdef R2S_WITH_ACTIONS
#define REHANDSHAKE_FEATURES_ACTIONS 0x88u
#else
#define REHANDSHAKE_FEATURES_ACTIONS 0x00u
#endif
#define REHANDSHAKE_FEATURES (REHANDSHAKE_FEATURES_BASE | REHANDSHAKE_FEATURES_LOG | \
  REHANDSHAKE_FEATURES_TIME | REHANDSHAKE_FEATURES_PARAMS | \
  REHANDSHAKE_FEATURES_SERVICES | REHANDSHAKE_FEATURES_ACTIONS)

/* The announced table for the one-topic tests: the shape of
 * spec/vectors/frames/topic.yaml, so the TOPIC the core sends carries the
 * vector's payload. */
static const r2s_topic_t one_topic[] = {
  {0x10u, 0x03u, {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u}, "std_msgs/msg/Float32",
    "float"},
};

/* The TOPIC payload the one-topic table announces, byte for byte the payload
 * of spec/vectors/frames/topic.yaml. */
static const uint8_t topic_frame_payload[] = {
  0x04u, 0x00u, 0x10u, 0x03u, 0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x14u,
  's', 't', 'd', '_', 'm', 's', 'g', 's', '/', 'm', 's', 'g', '/',
  'F', 'l', 'o', 'a', 't', '3', '2', 0x05u, 'f', 'l', 'o', 'a', 't'
};

static uint8_t wire[WIRE_MAX];

static void configure(const r2s_topic_t *topics, uint8_t count)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", topics, count));
  r2s_init();
}

/* Queues bytes one at a time, spinning after each, as a slow link delivers
 * them. */
static void feed_slow(const uint8_t *data, uint16_t len)
{
  for (uint16_t i = 0u; i < len; i++) {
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

/* Builds the HELLO payload the configuration announces, with the caller's
 * token and topic count. */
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
  out[15] = REHANDSHAKE_FEATURES;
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

/* Half a second and two seconds in ticks: the heartbeat period and the link
 * timeout, in the tick rate the linked core runs at. */
#define HALF_SECOND_TICKS (R2S_TICK_HZ / 2u)
#define TIMEOUT_TICKS (2u * R2S_TICK_HZ)

/* Moves to CONNECTED the way the handshake does: READY with a nonzero
 * token, answered in ANNOUNCING. */
static void connect(void)
{
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
}

/* covers: SES-2, SES-6, SES-7, SES-8, SES-11, FRM-4 */
void test_rehandshake_restarts_every_seq_after_a_full_cycle(void)
{
  const uint8_t topic_req[] = {0x03u, 0x00u};
  const uint8_t status[] = {0x05u, 0x10u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t ready_again[] = {0x06u, 0x02u, 0x00u, 0x00u, 0x00u};
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  /* Three host frames accepted before the first heartbeat, five before the
   * last one; nothing dropped, no CRC errors, no overflows. */
  const uint8_t heartbeat_first[] = {0x03u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
  const uint8_t heartbeat_last[] = {0x05u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
  uint8_t expected[64];
  uint16_t len;

  configure(one_topic, 1);
  len = hello_payload(expected, 0u, 1);
  assert_tx(0, 0, 0, expected, len);
  feed_host(0, 0, topic_req, sizeof topic_req);
  assert_tx(1, 0, 1, topic_frame_payload, sizeof topic_frame_payload);
  feed_host(0, 1, status, sizeof status);
  feed_host(0, 2, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());

  fake_port_advance(HALF_SECOND_TICKS);
  r2s_spin_some();
  assert_tx(2, 4, 0, heartbeat_first, sizeof heartbeat_first);
  fake_port_advance(HALF_SECOND_TICKS);
  r2s_spin_some();
  assert_tx(3, 4, 1, heartbeat_first, sizeof heartbeat_first);

  /* The link times out and the session returns to ANNOUNCING. */
  fake_port_advance(TIMEOUT_TICKS);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  len = hello_payload(expected, 1u, 1);
  feed_host(0, 3, hello_req, sizeof hello_req);
  assert_tx(4, 0, 0, expected, len);

  /* The second READY restarts the control and heartbeat seqs again. */
  feed_host(0, 4, ready_again, sizeof ready_again);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  fake_port_advance(HALF_SECOND_TICKS);
  r2s_spin_some();
  assert_tx(5, 4, 0, heartbeat_last, sizeof heartbeat_last);
}

/* covers: REL-2 */
void test_rehandshake_stray_ack_leaves_the_link_whole(void)
{
  /* An ack naming no outstanding reliable frame: a duplicate or a
   * stranger. */
  const uint8_t stray[] = {0x03u, 0x09u};

  configure(one_topic, 1);
  connect();
  fake_port_tx_clear();
  feed_host(6, 0, stray, sizeof stray);
  /* Nothing answers it, and the link stays up. */
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
}

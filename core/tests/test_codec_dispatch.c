// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The handwritten firmware through the fake port: publish gating, dispatch,
 * gap counting and the announced narrow flag. */
#include <float.h>
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "handwritten.h"
#include "r2s/r2s.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "unity.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

static uint8_t wire[WIRE_MAX];

static geometry_msgs__msg__Twist got_cmd_vel;
static uint8_t got_calls;

void r2s_on_cmd_vel(const geometry_msgs__msg__Twist *msg)
{
  got_cmd_vel = *msg;
  got_calls++;
}

void r2s_on_cmd_str(const std_msgs__msg__String *msg)
{
  (void)msg;
}

/* The same announced topics with the narrow flag set, so the tests can use
 * the announced flags rather than the build's own ([CTL-5]). */
static const r2s_topic_t narrow_topics[] = {
  {R2S_HANDWRITTEN_BATTERY_ID,
    0x02u,
    {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u},
    "std_msgs/msg/Float32",
    "battery"},
  {R2S_HANDWRITTEN_CMD_VEL_ID,
    0x03u,
    {0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u},
    "geometry_msgs/msg/Twist",
    "cmd_vel"},
  {R2S_HANDWRITTEN_LOG_TEXT_ID,
    0x02u,
    {0x20u, 0x21u, 0x22u, 0x23u, 0x24u, 0x25u, 0x26u, 0x27u},
    "std_msgs/msg/String",
    "log_text"},
};

static void configure(void)
{
  got_calls = 0u;
  memset(&got_cmd_vel, 0, sizeof got_cmd_vel);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  r2s_init();
}

/* Queues bytes one at a time, spinning after each, as a slow link delivers. */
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

static void handshake(void)
{
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t topic_req0[] = {0x03u, 0x00u};
  const uint8_t topic_req1[] = {0x03u, 0x01u};
  const uint8_t status_battery[] = {0x05u, R2S_HANDWRITTEN_BATTERY_ID, 0x00u};
  const uint8_t status_cmd_vel[] = {0x05u, R2S_HANDWRITTEN_CMD_VEL_ID, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, topic_req0, sizeof topic_req0);
  feed_host(0, 2, topic_req1, sizeof topic_req1);
  feed_host(0, 3, status_battery, sizeof status_battery);
  feed_host(0, 4, status_cmd_vel, sizeof status_cmd_vel);
  feed_host(0, 5, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
}

/* Encodes a Twist the long way round, so the link tests pin the wiring while
 * the vector test pins the bytes. */
static uint16_t twist_payload(uint8_t *out, const geometry_msgs__msg__Twist *msg, uint8_t narrow)
{
  r2s_codec_out_t sink = {out, R2S_MAX_FRAME, 0u, 0u};
  uint8_t field = 0xFFu;

  TEST_ASSERT_EQUAL_INT8(
        R2S_OK,
    r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_TWIST, msg, narrow, &sink, &field));
  return sink.len;
}

/* Checks the index-th captured frame against the wire form of its payload. */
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
  R2S_ASSERT_BYTES(expected, (uint16_t)(expected_len - 1u), encoded, encoded_len, label);
}

/* covers: SES-4, ERR-1, ERR-2, ERR-3, ERR-6 */
void test_codec_publish_while_announcing_reports_not_connected_once(void)
{
  std_msgs__msg__Float32 battery = {1.5f};
  /* code 5, battery, one occurrence, no field. */
  const uint8_t report[] = {0x05u, R2S_HANDWRITTEN_BATTERY_ID, 0x01u, 0x00u, 0xFFu};
  static uint8_t expected[WIRE_MAX];
  uint16_t expected_len = r2s_test_frame(expected, 5u, 0, report, sizeof report);
  uint16_t encoded_len;
  const uint8_t *encoded;

  configure();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED, r2s_publish_battery(&battery));
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  encoded = fake_port_tx_frame(1, &encoded_len);
  TEST_ASSERT_NOT_NULL(encoded);
  R2S_ASSERT_BYTES(expected, (uint16_t)(expected_len - 1u), encoded, encoded_len, "error report");
}

/* covers: FRM-4, FRM-5 */
void test_codec_publish_sends_frames_with_per_topic_sequence(void)
{
  std_msgs__msg__Float32 battery = {1.5f};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  configure();
  handshake();
  fake_port_tx_clear();
  {
    r2s_codec_out_t sink = {payload, (uint16_t)sizeof payload, 0u, 0u};
    uint8_t field = 0xFFu;

    TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_FLOAT32,
                                                        &battery, 0u, &sink, &field));
    len = sink.len;
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_battery(&battery));
  assert_tx(0, R2S_HANDWRITTEN_BATTERY_ID, 0, payload, len);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_battery(&battery));
  assert_tx(1, R2S_HANDWRITTEN_BATTERY_ID, 1, payload, len);
}

void test_codec_publish_rejected_topic_sends_nothing(void)
{
  const uint8_t status_rejected[] = {0x05u, R2S_HANDWRITTEN_BATTERY_ID, 0x02u};
  std_msgs__msg__Float32 battery = {1.5f};

  configure();
  handshake();
  feed_host(0, 6, status_rejected, sizeof status_rejected);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TOPIC_REJECTED, r2s_publish_battery(&battery));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* A topic nobody registered while the link is down reports not-connected:
 * the connection check comes before the registry lookup. */
void test_codec_publish_unknown_topic_before_the_handshake_reports_not_connected(void)
{
  std_msgs__msg__Float32 battery = {1.5f};

  configure();
  TEST_ASSERT_EQUAL_INT8(
    R2S_ERR_NOT_CONNECTED,
    r2s_publish_msg(99u, &R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_FLOAT32, &battery));
}

void test_codec_publish_unconfigured_topic_sends_nothing(void)
{
  static const r2s_topic_t sub_only[] = {
    {R2S_HANDWRITTEN_CMD_VEL_ID, 0x01u, {0x10u}, "geometry_msgs/msg/Twist", "cmd_vel"},
  };
  std_msgs__msg__Float32 battery = {1.5f};

  got_calls = 0u;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", sub_only, 1u));
  r2s_init();
  handshake();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_REGISTERED, r2s_publish_battery(&battery));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: DSC-35 */
void test_codec_publish_bound_violation_sends_nothing(void)
{
  std_msgs__msg__String text;
  const uint8_t status_log_text[] = {0x05u, R2S_HANDWRITTEN_LOG_TEXT_ID, 0x00u};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  configure();
  handshake();
  feed_host(0, 6, status_log_text, sizeof status_log_text);
  memset(&text, 0, sizeof text);
  memcpy(text.data, "hi", 3u);
  {
    r2s_codec_out_t sink = {payload, (uint16_t)sizeof payload, 0u, 0u};
    uint8_t field = 0xFFu;

    TEST_ASSERT_EQUAL_INT8(R2S_OK,
      r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_STRING, &text,
                                                        0u, &sink, &field));
    len = sink.len;
  }
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_log_text(&text));
  assert_tx(0, R2S_HANDWRITTEN_LOG_TEXT_ID, 0, payload, len);
  memset(text.data, 'x', sizeof text.data);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_publish_log_text(&text));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

void test_codec_publish_without_space_sends_nothing(void)
{
  std_msgs__msg__Float32 battery = {1.5f};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  configure();
  handshake();
  {
    r2s_codec_out_t sink = {payload, (uint16_t)sizeof payload, 0u, 0u};
    uint8_t field = 0xFFu;

    TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_FLOAT32,
                                                        &battery, 0u, &sink, &field));
    len = sink.len;
  }
  fake_port_tx_clear();
  fake_port_set_tx_free(9u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY, r2s_publish_battery(&battery));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_battery(&battery));
  assert_tx(0, R2S_HANDWRITTEN_BATTERY_ID, 0, payload, len);
}

/* A message the tx_free hook mutates between a publish's measure and stream
 * passes: the hook runs in the only core call between the two passes. */
static std_msgs__msg__String s_mutable_text;
static uint8_t s_mutate_mode;

/* Hands everything captured on the wire to a receiver and returns how many
 * frames it accepts, with the seq of the last one: a cut-off frame reaches
 * the port but never counts here. */
static uint16_t accepted_frames(uint8_t *seq)
{
  r2s_frame_t frame;
  uint16_t accepted = 0u;
  uint16_t len;
  const uint8_t *tx = fake_port_tx(&len);

  fake_port_queue_rx(tx, len);
  while (r2s_framer_poll(&frame) != 0u) {
    accepted++;
    *seq = frame.data[1];
    r2s_framer_release();
  }
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_rx_pending());
  return accepted;
}

static void mutate_text(void)
{
  switch (s_mutate_mode) {
    case 1u:
      /* Grows within the bound: the stream pass feeds more than measured. */
      memcpy(s_mutable_text.data, "hixxxxx", 8u);
      break;
    case 2u:
      /* Shrinks: the stream pass feeds fewer bytes than declared. */
      s_mutable_text.data[1] = 0;
      break;
    default:
      /* Breaks the bound the measure pass accepted. */
      memset(s_mutable_text.data, 'x', sizeof s_mutable_text.data);
      break;
  }
}

/* covers: FRM-4, FRM-5 */
void test_codec_publish_grown_message_fails_without_advancing_seq(void)
{
  const uint8_t status_log_text[] = {0x05u, R2S_HANDWRITTEN_LOG_TEXT_ID, 0x00u};
  uint8_t index;
  uint8_t before;
  uint8_t seq = 0xFFu;

  configure();
  handshake();
  feed_host(0, 6, status_log_text, sizeof status_log_text);
  fake_port_tx_clear();
  memset(&s_mutable_text, 0, sizeof s_mutable_text);
  memcpy(s_mutable_text.data, "hi", 3u);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_LOG_TEXT_ID);
  before = r2s_session_tx_seq(index);
  s_mutate_mode = 1u;
  fake_port_once_on_tx_free(mutate_text);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_publish_log_text(&s_mutable_text));
  TEST_ASSERT_EQUAL_UINT16(0, accepted_frames(&seq));
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
  TEST_ASSERT_EQUAL_UINT8(before, r2s_session_tx_seq(index));

  /* The next publish carries the held seq, and the wire carries it once. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_log_text(&s_mutable_text));
  TEST_ASSERT_EQUAL_UINT16(1, accepted_frames(&seq));
  TEST_ASSERT_EQUAL_UINT8(before, seq);
}

/* covers: FRM-4, FRM-5 */
void test_codec_publish_shrunk_message_fails_without_advancing_seq(void)
{
  const uint8_t status_log_text[] = {0x05u, R2S_HANDWRITTEN_LOG_TEXT_ID, 0x00u};
  uint8_t index;
  uint8_t before;
  uint8_t seq = 0xFFu;

  configure();
  handshake();
  feed_host(0, 6, status_log_text, sizeof status_log_text);
  fake_port_tx_clear();
  memset(&s_mutable_text, 0, sizeof s_mutable_text);
  memcpy(s_mutable_text.data, "hixxxxx", 8u);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_LOG_TEXT_ID);
  before = r2s_session_tx_seq(index);
  s_mutate_mode = 2u;
  fake_port_once_on_tx_free(mutate_text);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_publish_log_text(&s_mutable_text));
  TEST_ASSERT_EQUAL_UINT16(0, accepted_frames(&seq));
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
  TEST_ASSERT_EQUAL_UINT8(before, r2s_session_tx_seq(index));
}

/* covers: FRM-4, FRM-5, DSC-35 */
void test_codec_publish_message_over_bound_on_second_pass_fails_without_advancing_seq(void)
{
  const uint8_t status_log_text[] = {0x05u, R2S_HANDWRITTEN_LOG_TEXT_ID, 0x00u};
  uint8_t index;
  uint8_t before;
  uint8_t seq = 0xFFu;

  configure();
  handshake();
  feed_host(0, 6, status_log_text, sizeof status_log_text);
  fake_port_tx_clear();
  memset(&s_mutable_text, 0, sizeof s_mutable_text);
  memcpy(s_mutable_text.data, "hi", 3u);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_LOG_TEXT_ID);
  before = r2s_session_tx_seq(index);
  s_mutate_mode = 3u;
  fake_port_once_on_tx_free(mutate_text);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_publish_log_text(&s_mutable_text));
  TEST_ASSERT_EQUAL_UINT16(0, accepted_frames(&seq));
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
  TEST_ASSERT_EQUAL_UINT8(before, r2s_session_tx_seq(index));
}

/* A bounded string, then a bool: the encoder refuses a bool above 1 without
 * feeding a byte, so the stream pass can fail after any number of bytes. */
typedef struct
{
  char name[9];
  uint8_t flag;
} named_flag_t;

static const uint8_t named_flag_types[] = {0x0Au, 0x00u, 0x00u, 0x00u, 0x02u};
static const uint8_t named_flag_fields[] = {
  R2S_CODEC_STR, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x08u, 0x00u,   /* string<=8 at 0 */
  R2S_CODEC_BOOL, 0x00u, 0x09u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,  /* bool at 9 */
};
static const r2s_codec_table_t named_flag_table = {
  named_flag_types, 1u, named_flag_fields, 2u
};

static named_flag_t s_named_flag;
static const char *s_next_name;

static void mutate_named_flag(void)
{
  memset(s_named_flag.name, 0, sizeof s_named_flag.name);
  memcpy(s_named_flag.name, s_next_name, strlen(s_next_name));
  s_named_flag.flag = 2u;
}

/* The stream pass fails on the bool one byte short of the declared length,
 * exactly at it, and one byte past it. */
/* covers: FRM-4, FRM-5, DSC-35 */
void test_codec_publish_failure_without_a_byte_leaves_no_valid_frame(void)
{
  static const char *const names[] = {"ab", "abc", "abcd"};
  const uint8_t status_log_text[] = {0x05u, R2S_HANDWRITTEN_LOG_TEXT_ID, 0x00u};
  uint8_t index;
  uint8_t i;

  configure();
  handshake();
  feed_host(0, 6, status_log_text, sizeof status_log_text);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_LOG_TEXT_ID);
  for (i = 0u; i < 3u; i++) {
    uint8_t before = r2s_session_tx_seq(index);
    uint8_t seq = 0xFFu;

    fake_port_tx_clear();
    memset(&s_named_flag, 0, sizeof s_named_flag);
    memcpy(s_named_flag.name, "ab", 3u);
    s_named_flag.flag = 1u;
    s_next_name = names[i];
    fake_port_once_on_tx_free(mutate_named_flag);
    TEST_ASSERT_EQUAL_INT8(
      R2S_ERR_BOUNDS,
      r2s_publish_msg(R2S_HANDWRITTEN_LOG_TEXT_ID, &named_flag_table, 0u, &s_named_flag));
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(0, accepted_frames(&seq), names[i]);
    TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
    TEST_ASSERT_EQUAL_UINT8(before, r2s_session_tx_seq(index));

    /* The next publish carries the held seq, and the wire carries it once. */
    fake_port_tx_clear();
    s_named_flag.flag = 1u;
    TEST_ASSERT_EQUAL_INT8(
      R2S_OK,
      r2s_publish_msg(R2S_HANDWRITTEN_LOG_TEXT_ID, &named_flag_table, 0u, &s_named_flag));
    TEST_ASSERT_EQUAL_UINT16(1, accepted_frames(&seq));
    TEST_ASSERT_EQUAL_UINT8(before, seq);
  }
}

/* Sequence numbers are per topic: a narrow and a wide topic count apart, and
 * a failed publish on one leaves the other's count where it was. */
/* covers: FRM-4, FRM-5, CTL-5 */
void test_codec_publish_seq_is_independent_per_topic_across_narrow_flags(void)
{
  static r2s_topic_t mixed[3];
  const uint8_t status_log_text[] = {0x05u, R2S_HANDWRITTEN_LOG_TEXT_ID, 0x00u};
  std_msgs__msg__Float32 battery = {1.5f};
  uint8_t battery_index;
  uint8_t text_index;

  memcpy(mixed, narrow_topics, sizeof mixed);
  mixed[2].flags = 0x00u;
  got_calls = 0u;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", mixed, 3u));
  r2s_init();
  handshake();
  feed_host(0, 6, status_log_text, sizeof status_log_text);
  fake_port_tx_clear();
  battery_index = r2s_session_find_topic(R2S_HANDWRITTEN_BATTERY_ID);
  text_index = r2s_session_find_topic(R2S_HANDWRITTEN_LOG_TEXT_ID);
  TEST_ASSERT_NOT_EQUAL_UINT8(0u, r2s_session_topic_flags(battery_index) & R2S_TOPIC_FLAG_NARROW);
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_session_topic_flags(text_index) & R2S_TOPIC_FLAG_NARROW);

  memset(&s_mutable_text, 0, sizeof s_mutable_text);
  memcpy(s_mutable_text.data, "hi", 3u);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_battery(&battery));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_battery(&battery));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_log_text(&s_mutable_text));
  TEST_ASSERT_EQUAL_UINT8(2u, r2s_session_tx_seq(battery_index));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_session_tx_seq(text_index));

  s_mutate_mode = 3u;
  fake_port_once_on_tx_free(mutate_text);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_publish_log_text(&s_mutable_text));
  TEST_ASSERT_EQUAL_UINT16(1, r2s_tx_test_take_end_failures());
  TEST_ASSERT_EQUAL_UINT8(2u, r2s_session_tx_seq(battery_index));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_session_tx_seq(text_index));

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_publish_battery(&battery));
  TEST_ASSERT_EQUAL_UINT8(3u, r2s_session_tx_seq(battery_index));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_session_tx_seq(text_index));
}

/* A bounded byte run past the largest frame: the measure pass accepts it, so
 * only the frame bound in r2s_tx_begin refuses it, and that refusal is not a
 * busy link. */
typedef struct
{
  uint8_t data[600];
  uint16_t size;
} oversize_t;

static const uint8_t oversize_types[] = {0x5Au, 0x02u, 0x00u, 0x00u, 0x01u};
static const uint8_t oversize_fields[] = {
  0x01u, 0x82u, 0x00u, 0x00u, 0x58u, 0x02u, 0x00u, 0x00u,   /* u8[<=600] at 0 */
};
static const r2s_codec_table_t oversize_table = {oversize_types, 1u, oversize_fields, 1u};

/* covers: FRM-4, FRM-5 */
void test_codec_publish_message_over_the_frame_bound_fails_without_advancing_seq(void)
{
  const uint8_t status_log_text[] = {0x05u, R2S_HANDWRITTEN_LOG_TEXT_ID, 0x00u};
  static oversize_t big;
  uint8_t index;
  uint8_t before;

  configure();
  handshake();
  feed_host(0, 6, status_log_text, sizeof status_log_text);
  fake_port_tx_clear();
  memset(big.data, 0x5Au, sizeof big.data);
  big.size = 600u;
  index = r2s_session_find_topic(R2S_HANDWRITTEN_LOG_TEXT_ID);
  before = r2s_session_tx_seq(index);
  TEST_ASSERT_EQUAL_INT8(
    R2S_ERR_BOUNDS, r2s_publish_msg(R2S_HANDWRITTEN_LOG_TEXT_ID, &oversize_table, 0u, &big));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT8(before, r2s_session_tx_seq(index));
}

/* covers: FRM-4, CTL-5 */
void test_codec_dispatch_msg_refuses_an_unknown_topic(void)
{
  static const uint8_t payload[] = {0u};
  std_msgs__msg__String text;
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  configure();
  handshake();
  TEST_ASSERT_EQUAL_INT8(
    R2S_ERR_TOPIC_REJECTED,
    r2s_dispatch_msg(
      99u, 0u, payload, sizeof payload, &R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_STRING, &text));
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(drops_before + 1u), r2s_framer_counters()->dropped_frames);
}

/* covers: FRM-4, CTL-5 */
void test_codec_dispatch_msg_refuses_a_topic_the_host_rejected(void)
{
  const uint8_t status_rejected[] = {0x05u, R2S_HANDWRITTEN_CMD_STR_ID, 0x02u};
  static const uint8_t payload[] = {0u};
  std_msgs__msg__String text;
  uint16_t drops_before;

  configure();
  handshake();
  feed_host(0, 6, status_rejected, sizeof status_rejected);
  drops_before = r2s_framer_counters()->dropped_frames;
  TEST_ASSERT_EQUAL_INT8(
    R2S_ERR_TOPIC_REJECTED,
    r2s_dispatch_msg(
      R2S_HANDWRITTEN_CMD_STR_ID, 0u, payload, sizeof payload, &R2S_HANDWRITTEN_TABLE,
      R2S_HANDWRITTEN_STRING, &text));
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(drops_before + 1u), r2s_framer_counters()->dropped_frames);
}

/* The session returns the flags it was configured with, which publish and
 * dispatch read for the narrow decision. */
void test_codec_announced_flags_carry_narrow_on_32_bit_doubles(void)
{
  uint8_t index;

  configure();
  TEST_ASSERT_EQUAL_UINT8((uint8_t)(DBL_MANT_DIG == FLT_MANT_DIG), R2S_HANDWRITTEN_NARROW != 0u);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_BATTERY_ID);
  TEST_ASSERT_NOT_EQUAL_UINT8(0xFFu, index);
  TEST_ASSERT_EQUAL_UINT8(
    R2S_HANDWRITTEN_NARROW, r2s_session_topic_flags(index) & R2S_TOPIC_FLAG_NARROW);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_CMD_VEL_ID);
  TEST_ASSERT_NOT_EQUAL_UINT8(0xFFu, index);
  TEST_ASSERT_EQUAL_UINT8(
    R2S_HANDWRITTEN_NARROW, r2s_session_topic_flags(index) & R2S_TOPIC_FLAG_NARROW);
}

void test_codec_subscribe_dispatches_to_the_handler(void)
{
  static const geometry_msgs__msg__Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  configure();
  handshake();
  len = twist_payload(payload, &sent, 0u);
  TEST_ASSERT_EQUAL_UINT16(48, len);
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 0, payload, len);
  TEST_ASSERT_EQUAL_UINT8(1, got_calls);
  TEST_ASSERT_EQUAL_MEMORY(&sent, &got_cmd_vel, sizeof sent);
}

/* covers: FRM-15 */
void test_codec_gap_counts_lost_frames_without_dropping(void)
{
  static const geometry_msgs__msg__Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;
  uint8_t index;

  configure();
  handshake();
  len = twist_payload(payload, &sent, 0u);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_CMD_VEL_ID);
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 0, payload, len);
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 1, payload, len);
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 3, payload, len);
  TEST_ASSERT_EQUAL_UINT8(3, got_calls);
  TEST_ASSERT_EQUAL_UINT16(1, r2s_session_rx_lost(index));
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 4, payload, len);
  TEST_ASSERT_EQUAL_UINT8(4, got_calls);
  TEST_ASSERT_EQUAL_UINT16(1, r2s_session_rx_lost(index));
}

/* covers: FRM-15, SES-11 */
void test_codec_sequence_restarts_after_each_handshake(void)
{
  static const geometry_msgs__msg__Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t status_battery[] = {0x05u, R2S_HANDWRITTEN_BATTERY_ID, 0x00u};
  const uint8_t status_cmd_vel[] = {0x05u, R2S_HANDWRITTEN_CMD_VEL_ID, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  uint16_t len;
  uint8_t index;

  configure();
  handshake();
  len = twist_payload(payload, &sent, 0u);
  index = r2s_session_find_topic(R2S_HANDWRITTEN_CMD_VEL_ID);
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 250, payload, len);
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 255, payload, len);
  TEST_ASSERT_EQUAL_UINT16(254, r2s_session_rx_lost(index));
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 0, payload, len);
  TEST_ASSERT_EQUAL_UINT16(254, r2s_session_rx_lost(index));
  TEST_ASSERT_EQUAL_UINT8(3, got_calls);
  feed_host(0, 6, hello_req, sizeof hello_req);
  feed_host(0, 7, status_battery, sizeof status_battery);
  feed_host(0, 8, status_cmd_vel, sizeof status_cmd_vel);
  feed_host(0, 9, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 5, payload, len);
  TEST_ASSERT_EQUAL_UINT8(4, got_calls);
  TEST_ASSERT_EQUAL_UINT16(259, r2s_session_rx_lost(index));
}

/* covers: CTL-5 */
void test_codec_narrow_uses_the_announced_flags(void)
{
  static const geometry_msgs__msg__Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len = twist_payload(payload, &sent, 1u);
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  TEST_ASSERT_EQUAL_UINT16(24, len);
  configure();
  handshake();
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 0, payload, len);
  TEST_ASSERT_EQUAL_UINT8(0, got_calls);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(drops_before + 1u), r2s_framer_counters()->dropped_frames);

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", narrow_topics, 3u));
  handshake();
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 0, payload, len);
  TEST_ASSERT_EQUAL_UINT8(1, got_calls);
  TEST_ASSERT_EQUAL_MEMORY(&sent, &got_cmd_vel, sizeof sent);
}

/* covers: DSC-36 */
void test_codec_decode_failure_drops_without_calling_the_handler(void)
{
  static const geometry_msgs__msg__Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME + 1u];
  uint16_t len = twist_payload(payload, &sent, 0u);
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  payload[len] = 0xFFu;
  configure();
  handshake();
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 0, payload, (uint16_t)(len + 1u));
  TEST_ASSERT_EQUAL_UINT8(0, got_calls);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(drops_before + 1u), r2s_framer_counters()->dropped_frames);
}

void test_codec_frame_on_unknown_or_publish_topic_is_refused(void)
{
  static const geometry_msgs__msg__Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len = twist_payload(payload, &sent, 0u);
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  configure();
  handshake();
  /* 19 is cmd_str since the fourth topic landed, so the probe uses 20. */
  feed_host(20, 0, payload, len);
  feed_host(R2S_HANDWRITTEN_BATTERY_ID, 0, payload, len);
  TEST_ASSERT_EQUAL_UINT8(0, got_calls);
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(drops_before + 2u), r2s_framer_counters()->dropped_frames);
}

/* A spin from inside a dispatch serves nothing: the framer still holds
 * the frame being dispatched, so a nested poll would redeliver it. */
void test_codec_spin_while_dispatched_leaves_the_frame_queued(void)
{
  static const geometry_msgs__msg__Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  configure();
  handshake();
  len = twist_payload(payload, &sent, 0u);
  r2s_dispatch_enter();
  feed_host(R2S_HANDWRITTEN_CMD_VEL_ID, 0, payload, len);
  TEST_ASSERT_EQUAL_UINT8(0, got_calls);
  r2s_dispatch_exit();
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, got_calls);
  TEST_ASSERT_EQUAL_MEMORY(&sent, &got_cmd_vel, sizeof sent);
}

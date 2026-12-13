// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The runtime API through the fake port: registration order, the ids and
 * flags the table carries, the publish gates, the dispatch round trip and
 * the errors the closed registration raises. */
#include <float.h>
#include <stdio.h>
#include <string.h>

/* The fake port's header carries no C linkage guard, and this file is C++. */
extern "C" {
#include "fake_port.h"
}
#include "frames.h"
#include "handwritten.h"
#include "r2s/r2s.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_topics.h"
#include "r2s/runtime.hpp"
#include "unity.h"

/* The message types the tests publish and receive are the ones the
 * handwritten fixture describes, so the wire form is the one the core's
 * vectors pin. */
typedef std_msgs__msg__Float32 Float32;
typedef geometry_msgs__msg__Twist Twist;
typedef std_msgs__msg__String String;

static const uint8_t s_float32_hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
static const uint8_t s_twist_hash[8] = {0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u};
static const uint8_t s_string_hash[8] = {0x20u, 0x21u, 0x22u, 0x23u, 0x24u, 0x25u, 0x26u, 0x27u};

namespace r2s
{
template<>
struct msg_traits<Float32>
{
  static const r2s_codec_table_t * table()
  {
    return &R2S_HANDWRITTEN_TABLE;
  }
  static uint16_t type_index()
  {
    return R2S_HANDWRITTEN_FLOAT32;
  }
  static const char * type_name()
  {
    return "std_msgs/msg/Float32";
  }
  static const uint8_t * type_hash()
  {
    return s_float32_hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 4u;
  }
};

template<>
struct msg_traits<Twist>
{
  static const r2s_codec_table_t * table()
  {
    return &R2S_HANDWRITTEN_TABLE;
  }
  static uint16_t type_index()
  {
    return R2S_HANDWRITTEN_TWIST;
  }
  static const char * type_name()
  {
    return "geometry_msgs/msg/Twist";
  }
  static const uint8_t * type_hash()
  {
    return s_twist_hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 48u;
  }
};

template<>
struct msg_traits<String>
{
  static const r2s_codec_table_t * table()
  {
    return &R2S_HANDWRITTEN_TABLE;
  }
  static uint16_t type_index()
  {
    return R2S_HANDWRITTEN_STRING;
  }
  static const char * type_name()
  {
    return "std_msgs/msg/String";
  }
  static const uint8_t * type_hash()
  {
    return s_string_hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 9u;
  }
};
} // namespace r2s

/* The narrow flag a build with 32-bit doubles carries on every topic
 * ([ENC-12]). */
#if DBL_MANT_DIG == FLT_MANT_DIG
#define NARROW_FLAG 0x02u
#else
#define NARROW_FLAG 0x00u
#endif

/* The id the first declared topic takes; the ids run from 16 in
 * construction order (FRM-3). */
#define FIRST_TOPIC_ID 16u

static uint8_t s_wire[R2S_FRAMER_RX_CAPACITY + 1u];
static Twist s_got_twist;
static uint8_t s_got_calls;
static Twist s_lambda_twist;
static uint8_t s_lambda_calls;

static void on_twist(const Twist & msg)
{
  s_got_twist = msg;
  s_got_calls++;
}

static String s_got_string;
static uint8_t s_got_string_calls;

static void on_string(const String & msg)
{
  s_got_string = msg;
  s_got_string_calls++;
}

/* Queues bytes one at a time, spinning after each, as a slow link
 * delivers. */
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
  uint16_t wire_len = r2s_test_frame(s_wire, topic_id, seq, payload, len);

  feed_slow(s_wire, wire_len);
}

/* The host's handshake: a hello request, a status per topic and the ready
 * frame that connects the session. */
static void handshake(uint8_t count)
{
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  uint8_t seq = 0u;
  uint8_t i;

  feed_host(0u, seq++, hello_req, sizeof hello_req);
  for (i = 0u; i < count; i++) {
    uint8_t status[] = {0x05u, (uint8_t)(FIRST_TOPIC_ID + i), 0x00u};

    feed_host(0u, seq++, status, sizeof status);
  }
  feed_host(0u, seq++, ready, sizeof ready);
}

/* The payload of a Twist, encoded the way the codec does. */
static uint16_t twist_payload(uint8_t *out, const Twist & msg, uint8_t narrow)
{
  r2s_codec_out_t sink = {out, R2S_MAX_FRAME, 0u, 0u};
  uint8_t field = 0xFFu;

  TEST_ASSERT_EQUAL_INT8(
        R2S_OK,
    r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_TWIST, &msg, narrow, &sink, &field));
  return sink.len;
}

/* The index-th captured frame against the wire form of its payload. */
static void assert_tx(
  uint16_t index, uint8_t topic_id, uint8_t seq, const uint8_t *payload,
  uint16_t payload_len)
{
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 1u];
  char label[64];
  uint16_t encoded_len;
  const uint8_t *encoded;
  uint16_t expected_len = r2s_test_frame(expected, topic_id, seq, payload, payload_len);

  snprintf(label, sizeof label, "tx frame %u", index);
  encoded = fake_port_tx_frame(index, &encoded_len);
  TEST_ASSERT_NOT_NULL_MESSAGE(encoded, label);
  TEST_ASSERT_EQUAL_UINT16(expected_len - 1u, encoded_len);
  TEST_ASSERT_EQUAL_MEMORY(expected, encoded, expected_len - 1u);
}

/* covers: FRM-3 */
void test_runtime_topics_take_the_ids_from_16_in_construction_order(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);

  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(2, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(FIRST_TOPIC_ID, r2s_topic_get(0)->topic_id);
  TEST_ASSERT_EQUAL_UINT8(FIRST_TOPIC_ID + 1u, r2s_topic_get(1)->topic_id);
}

/* covers: CTL-4 */
void test_runtime_publisher_and_subscriber_carry_their_direction_flags(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);

  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(NARROW_FLAG, r2s_topic_get(0)->flags & 0xFEu);
  TEST_ASSERT_EQUAL_UINT8(0x00u, r2s_topic_get(0)->flags & 0x01u);
  TEST_ASSERT_EQUAL_UINT8(0x01u, r2s_topic_get(1)->flags & 0x01u);
}

/* covers: CTL-4 */
void test_runtime_default_registration_announces_best_effort(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);

  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0x00u, r2s_topic_get(0)->flags & 0x0Cu);
  TEST_ASSERT_EQUAL_UINT8(0x00u, r2s_topic_get(1)->flags & 0x0Cu);
}

/* covers: CTL-4 */
void test_runtime_publisher_with_keep_latest_announces_the_flag(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery", r2s::QoS::KeepLatest);

  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0x04u, r2s_topic_get(0)->flags & 0x0Cu);
  TEST_ASSERT_EQUAL_UINT8(0x00u, r2s_topic_get(0)->flags & 0x01u);
}

/* covers: CTL-4 */
void test_runtime_subscription_with_reliable_announces_the_flag(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist, r2s::QoS::Reliable);

  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0x08u, r2s_topic_get(0)->flags & 0x0Cu);
  TEST_ASSERT_EQUAL_UINT8(0x01u, r2s_topic_get(0)->flags & 0x01u);
}

/* covers: CTL-12 */
void test_runtime_table_announces_the_type_name_and_hash(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");

  node.spin_some();
  TEST_ASSERT_EQUAL_STRING("std_msgs/msg/Float32", r2s_topic_get(0)->type_name);
  TEST_ASSERT_EQUAL_STRING("battery", r2s_topic_get(0)->topic_name);
  TEST_ASSERT_EQUAL_MEMORY(s_float32_hash, r2s_topic_get(0)->type_hash, 8u);
}

/* covers: CTL-4 */
void test_runtime_static_arrays_and_names_announce(void)
{
  static const char node_name[] = "base_controller";
  static const char pub_name[] = "battery";
  static const char sub_name[] = "cmd_vel";
  static const char * computed_name = "log_text";
  r2s::Node node(node_name);
  r2s::Publisher<Float32> battery_pub(node, pub_name);
  r2s::Subscription<Twist> cmd_vel_sub(node, sub_name, on_twist);
  r2s::Subscription<String> log_text_sub(node, r2s::static_name(computed_name), on_string);

  node.spin_some();
  TEST_ASSERT_FALSE(node.registration_error());
  TEST_ASSERT_EQUAL_UINT8(3, r2s_topic_count());
  TEST_ASSERT_EQUAL_STRING("battery", r2s_topic_get(0)->topic_name);
  TEST_ASSERT_EQUAL_STRING("cmd_vel", r2s_topic_get(1)->topic_name);
  TEST_ASSERT_EQUAL_STRING("log_text", r2s_topic_get(2)->topic_name);
}

/* covers: SES-4, ERR-1, ERR-2, ERR-3, ERR-6 */
void test_runtime_publish_before_the_handshake_reports_not_connected_once(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  Float32 battery = {1.5f};
  /* code 5, battery, one occurrence, no field. */
  const uint8_t report[] = {0x05u, FIRST_TOPIC_ID, 0x01u, 0x00u, 0xFFu};

  node.spin_some();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED, battery_pub.publish(battery));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 5u, 0u, report, sizeof report);
}

/* covers: FRM-4, FRM-5 */
void test_runtime_publish_sends_the_frame_with_the_topic_sequence(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  Float32 battery = {1.5f};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  {
    r2s_codec_out_t sink = {payload, (uint16_t)sizeof payload, 0u, 0u};
    uint8_t field = 0xFFu;

    TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_FLOAT32,
                                                        &battery, 0u, &sink, &field));
    len = sink.len;
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, battery_pub.publish(battery));
  assert_tx(0, FIRST_TOPIC_ID, 0u, payload, len);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, battery_pub.publish(battery));
  assert_tx(1, FIRST_TOPIC_ID, 1u, payload, len);
}

void test_runtime_publish_on_a_rejected_topic_fails_and_sends_nothing(void)
{
  const uint8_t status_rejected[] = {0x05u, FIRST_TOPIC_ID, 0x02u};
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  Float32 battery = {1.5f};

  node.spin_some();
  handshake(1u);
  feed_host(0u, 6u, status_rejected, sizeof status_rejected);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TOPIC_REJECTED, battery_pub.publish(battery));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

void test_runtime_publish_without_space_in_the_port_sends_nothing(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  Float32 battery = {1.5f};

  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  fake_port_set_tx_free(2u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY, battery_pub.publish(battery));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
}

/* covers: FRM-15 */
void test_runtime_dispatch_calls_the_handler_with_the_decoded_message(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);
  const Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  s_got_calls = 0u;
  node.spin_some();
  handshake(1u);
  len = twist_payload(payload, sent, 0u);
  feed_host(FIRST_TOPIC_ID, 0u, payload, len);
  TEST_ASSERT_EQUAL_UINT8(1, s_got_calls);
  TEST_ASSERT_EQUAL_MEMORY(&sent, &s_got_twist, sizeof sent);
}

void test_runtime_dispatch_on_an_unknown_topic_is_refused(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);
  const Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  s_got_calls = 0u;
  node.spin_some();
  handshake(1u);
  len = twist_payload(payload, sent, 0u);
  feed_host(99u, 0u, payload, len);
  TEST_ASSERT_EQUAL_UINT8(0, s_got_calls);
  TEST_ASSERT_EQUAL_UINT16(drops_before + 1u, r2s_framer_counters()->dropped_frames);
}

/* covers: FRM-15 */
void test_runtime_dispatch_counts_the_lost_frames_of_a_gap(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);
  const Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;
  uint8_t index;

  s_got_calls = 0u;
  node.spin_some();
  handshake(1u);
  len = twist_payload(payload, sent, 0u);
  index = r2s_session_find_topic(FIRST_TOPIC_ID);
  TEST_ASSERT_NOT_EQUAL_UINT8(0xFFu, index);
  feed_host(FIRST_TOPIC_ID, 0u, payload, len);
  feed_host(FIRST_TOPIC_ID, 1u, payload, len);
  feed_host(FIRST_TOPIC_ID, 3u, payload, len);
  TEST_ASSERT_EQUAL_UINT8(3, s_got_calls);
  TEST_ASSERT_EQUAL_UINT16(1, r2s_session_rx_lost(index));
}

/* covers: ERR-4 */
void test_runtime_dispatch_reports_a_bound_violation_with_its_field(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<String> log_text_sub(node, "log_text", on_string);
  /* Nine characters against the handwritten bound of eight. */
  const uint8_t overlong[] = {0x09u, '1', '2', '3', '4', '5', '6', '7', '8', '9'};
  /* code 1, the subscribed topic, one occurrence, field 0. */
  const uint8_t report[] = {0x01u, FIRST_TOPIC_ID, 0x01u, 0x00u, 0x00u};
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  s_got_string_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(FIRST_TOPIC_ID, 0u, overlong, sizeof overlong);
  TEST_ASSERT_EQUAL_UINT8(0, s_got_string_calls);
  TEST_ASSERT_EQUAL_UINT16(drops_before + 1u, r2s_framer_counters()->dropped_frames);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 5u, 0u, report, sizeof report);
}

/* A shorter second message must read clean: the dispatch slot resets
 * before each decode, so bytes past the new NUL carry no older text. */
void test_runtime_second_shorter_string_reads_clean(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<String> log_text_sub(node, "log_text", on_string);
  const uint8_t long_text[] = {0x08u, 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h'};
  const uint8_t short_text[] = {0x02u, 'h', 'i'};

  s_got_string_calls = 0u;
  node.spin_some();
  handshake(1u);
  feed_host(FIRST_TOPIC_ID, 0u, long_text, sizeof long_text);
  TEST_ASSERT_EQUAL_UINT8(1, s_got_string_calls);
  feed_host(FIRST_TOPIC_ID, 1u, short_text, sizeof short_text);
  TEST_ASSERT_EQUAL_UINT8(2, s_got_string_calls);
  TEST_ASSERT_EQUAL_MEMORY("hi", s_got_string.data, 2u);
  TEST_ASSERT_EQUAL_UINT8(0u, (uint8_t)s_got_string.data[2]);
  TEST_ASSERT_EQUAL_UINT8(0u, (uint8_t)s_got_string.data[3]);
  TEST_ASSERT_EQUAL_UINT8(0u, (uint8_t)s_got_string.data[8]);
}

void test_runtime_topic_declared_after_the_first_spin_sets_the_error(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");

  node.spin_some();
  TEST_ASSERT_FALSE(node.registration_error());
  {
    r2s::Publisher<Float32> late_pub(node, "late");

    (void)late_pub;
  }
  TEST_ASSERT_TRUE(node.registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_topic_count());
}

/* The sketch's own spelling: a node named node, a publisher and a
 * subscription against it, and a capture-less lambda as the handler. */
static void on_twist_lambda(const Twist & msg)
{
  (void)msg;
  s_got_calls++;
}

void test_runtime_the_sketch_spelling_works(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist_lambda);
  Float32 battery = {1.5f};

  s_got_calls = 0u;
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(2, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(FIRST_TOPIC_ID, r2s_topic_get(0)->topic_id);
  TEST_ASSERT_EQUAL_UINT8(FIRST_TOPIC_ID + 1u, r2s_topic_get(1)->topic_id);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED, battery_pub.publish(battery));
}

void test_runtime_a_capture_less_lambda_is_a_valid_handler(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", [](const Twist & msg) {
      s_lambda_twist = msg;
      s_lambda_calls++;
    });
  const Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  s_lambda_calls = 0u;
  node.spin_some();
  handshake(1u);
  len = twist_payload(payload, sent, 0u);
  feed_host(FIRST_TOPIC_ID, 0u, payload, len);
  TEST_ASSERT_EQUAL_UINT8(1, s_lambda_calls);
  TEST_ASSERT_EQUAL_MEMORY(&sent, &s_lambda_twist, sizeof sent);
}

/* The port a node begins: the stub stands in for the Arduino stream, so
 * the host build proves the call a sketch makes. */
class StubPort
{
public:
  void begin(unsigned long baud)
  {
    m_baud = baud;
    m_begun = true;
  }
  unsigned long m_baud = 0UL;
  bool m_begun = false;
};

void test_runtime_begin_starts_the_port_at_the_given_baud(void)
{
  r2s::Node node("base_controller");
  StubPort port;

  node.begin(port, 115200UL);
  TEST_ASSERT_TRUE(port.m_begun);
  TEST_ASSERT_EQUAL_UINT32(115200UL, (uint32_t)port.m_baud);
}

void test_runtime_a_reset_empties_the_registry(void)
{
  {
    r2s::Node node("base_controller");
    r2s::Publisher<Float32> battery_pub(node, "battery");

    node.spin_some();
    TEST_ASSERT_EQUAL_UINT8(1, r2s_topic_count());
  }
  r2s_runtime_test_reset();
  r2s_test_reset();
  {
    r2s::Node node("base_controller");
    r2s::Publisher<Float32> battery_pub(node, "battery");

    node.spin_some();
    TEST_ASSERT_FALSE(node.registration_error());
    TEST_ASSERT_EQUAL_UINT8(1, r2s_topic_count());
    TEST_ASSERT_EQUAL_UINT8(FIRST_TOPIC_ID, r2s_topic_get(0)->topic_id);
  }
}

void test_runtime_second_node_sets_the_error(void)
{
  r2s::Node node("base_controller");
  r2s::Node other("other_controller");

  node.spin_some();
  TEST_ASSERT_TRUE(other.registration_error());
}

void test_runtime_node_reports_the_connection_and_the_tick(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");

  node.spin_some();
  TEST_ASSERT_FALSE(node.connected());
  handshake(1u);
  TEST_ASSERT_TRUE(node.connected());
  fake_port_set_tick(1234u);
  TEST_ASSERT_EQUAL_UINT32(1234u, node.now());
}

static r2s::Node *s_spin_node;
static uint8_t s_spin_calls;

static void on_twist_spinning(const Twist & msg)
{
  s_got_twist = msg;
  s_spin_calls++;
  s_spin_node->spin_some();
}

/* A spin from inside a callback serves nothing: the frame being dispatched
 * releases only after the handler returns, so a nested poll would
 * redeliver the same frame. */
void test_runtime_spin_from_a_callback_dispatches_the_frame_once(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist_spinning);
  const Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  s_spin_calls = 0u;
  s_spin_node = &node;
  node.spin_some();
  handshake(1u);
  len = twist_payload(payload, sent, 0u);
  feed_host(FIRST_TOPIC_ID, 0u, payload, len);
  TEST_ASSERT_EQUAL_UINT8(1, s_spin_calls);
  TEST_ASSERT_EQUAL_MEMORY(&sent, &s_got_twist, sizeof sent);
}

void test_runtime_destroyed_subscription_before_spin_receives_nothing(void)
{
  r2s::Node node("base_controller");
  {
    r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);
  }
  const Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  TEST_ASSERT_FALSE(node.registration_error());
  s_got_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  len = twist_payload(payload, sent, 0u);
  feed_host(FIRST_TOPIC_ID, 0u, payload, len);
  /* Refused without a report: the id stays announced, so no unknown
   * topic error leaves for it. */
  TEST_ASSERT_EQUAL_UINT8(0, s_got_calls);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

void test_runtime_destroyed_subscription_leaves_its_sibling_alive(void)
{
  r2s::Node node("base_controller");
  {
    r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);
  }
  r2s::Subscription<String> log_text_sub(node, "log_text", on_string);
  const Twist sent = {{1.5, -2.0, 0.5}, {1.0, -0.0, 3.0}};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;
  /* A two-character string against the handwritten bound of eight. */
  const uint8_t text[] = {0x02u, 'h', 'i'};

  TEST_ASSERT_FALSE(node.registration_error());
  s_got_calls = 0u;
  s_got_string_calls = 0u;
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(2, r2s_topic_count());
  handshake(2u);
  fake_port_tx_clear();
  len = twist_payload(payload, sent, 0u);
  feed_host(FIRST_TOPIC_ID, 0u, payload, len);
  feed_host((uint8_t)(FIRST_TOPIC_ID + 1u), 0u, text, sizeof text);
  TEST_ASSERT_EQUAL_UINT8(0, s_got_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_got_string_calls);
  TEST_ASSERT_EQUAL_MEMORY("hi", s_got_string.data, 2u);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

void test_runtime_destroyed_publisher_leaves_its_sibling_publishing(void)
{
  r2s::Node node("base_controller");
  {
    r2s::Publisher<Float32> dead_pub(node, "dead");
  }
  r2s::Publisher<Float32> battery_pub(node, "battery");
  Float32 battery = {1.5f};
  static uint8_t payload[R2S_MAX_FRAME];
  uint16_t len;

  TEST_ASSERT_FALSE(node.registration_error());
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(2, r2s_topic_count());
  handshake(2u);
  fake_port_tx_clear();
  {
    r2s_codec_out_t sink = {payload, (uint16_t)sizeof payload, 0u, 0u};
    uint8_t field = 0xFFu;

    TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_FLOAT32,
                                                        &battery, 0u, &sink, &field));
    len = sink.len;
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, battery_pub.publish(battery));
  assert_tx(0, (uint8_t)(FIRST_TOPIC_ID + 1u), 0u, payload, len);
}

void test_runtime_destroyed_subscription_after_spin_sets_the_error(void)
{
  r2s::Node node("base_controller");
  {
    r2s::Subscription<Twist> cmd_vel_sub(node, "cmd_vel", on_twist);

    node.spin_some();
  }
  TEST_ASSERT_TRUE(node.registration_error());
}

void test_runtime_destroyed_publisher_before_spin_leaves_no_error(void)
{
  r2s::Node node("base_controller");
  {
    r2s::Publisher<Float32> battery_pub(node, "battery");
  }

  TEST_ASSERT_FALSE(node.registration_error());
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, r2s_topic_count());
}

void test_runtime_destroyed_publisher_after_spin_sets_the_error(void)
{
  r2s::Node node("base_controller");
  {
    r2s::Publisher<Float32> battery_pub(node, "battery");

    node.spin_some();
  }
  TEST_ASSERT_TRUE(node.registration_error());
}

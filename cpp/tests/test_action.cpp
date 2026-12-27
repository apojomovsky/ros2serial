// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The action server through the fake port: registration, the walk bytes,
 * the goal and cancel callbacks, feedback and the terminal results. The
 * fake action carries Float32 goals, results and feedback, so the wire form
 * is the one the handwritten descriptors pin. */

#include <float.h>
#include <stdio.h>
#include <string.h>

/* The fake port's header carries no C linkage guard, and this file is C++. */
extern "C" {
#include "fake_port.h"
}
#include "frames.h"
#include "handwritten.h"
#include "r2s/action.hpp"
#include "r2s/r2s.h"
#include "r2s/r2s_actions.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"
#include "r2s/runtime.hpp"
#include "unity.h"

typedef std_msgs__msg__Float32 Float32;
typedef std_msgs__msg__String String;

struct Spin
{
  using Goal = Float32;
  using Result = Float32;
  using Feedback = Float32;
};

/* An action whose goal carries a bounded string, the shape the fixed-size
 * Spin goal cannot reach. */
struct Say
{
  using Goal = String;
  using Result = Float32;
  using Feedback = Float32;
};

static const uint8_t s_float_hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
static const uint8_t s_string_hash[8] = {0x20u, 0x21u, 0x22u, 0x23u, 0x24u, 0x25u, 0x26u, 0x27u};
static const uint8_t s_action_hash[8] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u};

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
    return s_float_hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 4u;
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

namespace action
{
template<>
struct traits<Spin>
{
  static const char * action_name()
  {
    return "spin";
  }
  static const char * type_name()
  {
    return "test_msgs/action/Fibonacci";
  }
  static const uint8_t * type_hash()
  {
    return s_action_hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 4u;
  }
};

template<>
struct traits<Say>
{
  static const char * action_name()
  {
    return "say";
  }
  static const char * type_name()
  {
    return "test_msgs/action/Say";
  }
  static const uint8_t * type_hash()
  {
    return s_action_hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 9u;
  }
};
} // namespace action
} // namespace r2s

/* The standing callbacks: each test names the decision the layer returns. */
static Float32 s_goal_seen;
static uint8_t s_goal_calls;
static r2s::action::GoalResponse s_goal_decision;
static uint8_t s_cancel_calls;
static r2s::action::CancelResponse s_cancel_decision;
static r2s::action::ServerGoalHandle<Spin> *s_handle;
static uint8_t s_accepted_calls;
static uint8_t s_lost_calls;
static uint8_t s_lost_spinning_calls;
static bool s_lost_saw_dispatch;
static r2s::Node *s_lost_node;

/* The accepted goal's handle. A goal the layer never accepted fails the
 * test here, instead of crashing the binary and hiding every other result. */
static r2s::action::ServerGoalHandle<Spin> & live_handle(void)
{
  TEST_ASSERT_NOT_NULL_MESSAGE(s_handle, "no goal was accepted");
  return *s_handle;
}

static r2s::action::GoalResponse on_goal(const Float32 & goal)
{
  s_goal_seen = goal;
  s_goal_calls++;
  return s_goal_decision;
}

static r2s::action::CancelResponse on_cancel(const Float32 & goal)
{
  (void)goal;
  s_cancel_calls++;
  return s_cancel_decision;
}

static void on_accepted(r2s::action::ServerGoalHandle<Spin> & handle)
{
  s_handle = &handle;
  s_accepted_calls++;
}

static void on_lost(r2s::action::ServerGoalHandle<Spin> & handle)
{
  (void)handle;
  s_lost_calls++;
}

static void on_lost_spinning(r2s::action::ServerGoalHandle<Spin> & handle)
{
  (void)handle;
  s_lost_spinning_calls++;
  s_lost_saw_dispatch = r2s::detail::in_dispatch() != 0u;
  s_lost_node->spin_some();
}

static String s_say_goal_seen;
static uint8_t s_say_goal_calls;
static uint8_t s_say_accepted_calls;
static uint8_t s_say_lost_calls;
static r2s::action::ServerGoalHandle<Say> *s_say_handle;

static r2s::action::GoalResponse on_say_goal(const String & goal)
{
  s_say_goal_seen = goal;
  s_say_goal_calls++;
  return r2s::action::GoalResponse::ACCEPT_AND_EXECUTE;
}

static r2s::action::CancelResponse on_say_cancel(const String & goal)
{
  (void)goal;
  return r2s::action::CancelResponse::ACCEPT;
}

static void on_say_accepted(r2s::action::ServerGoalHandle<Say> & handle)
{
  s_say_handle = &handle;
  s_say_accepted_calls++;
}

static void on_say_lost(r2s::action::ServerGoalHandle<Say> & handle)
{
  (void)handle;
  s_say_lost_calls++;
}

/* Null dispatch ends for the seam refusal tests: they never run. */
static void action_null_goal(
  void *server, uint8_t index, uint8_t goal_seq, const uint8_t *payload, uint16_t len)
{
  (void)server;
  (void)index;
  (void)goal_seq;
  (void)payload;
  (void)len;
}

static void action_null_cancel(void *server, uint8_t index, uint8_t goal_seq)
{
  (void)server;
  (void)index;
  (void)goal_seq;
}

static void reset_calls(void)
{
  s_goal_seen.data = 0.0f;
  s_goal_calls = 0u;
  s_goal_decision = r2s::action::GoalResponse::ACCEPT_AND_EXECUTE;
  s_cancel_calls = 0u;
  s_cancel_decision = r2s::action::CancelResponse::ACCEPT;
  s_handle = NULL;
  s_accepted_calls = 0u;
  s_lost_calls = 0u;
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
  static uint8_t wire[R2S_FRAMER_RX_CAPACITY + 1u];
  uint16_t wire_len = r2s_test_frame(wire, topic_id, seq, payload, len);

  feed_slow(wire, wire_len);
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

/* One Float32 packed the way the codec packs it. */
static uint16_t pack_float(float value, uint8_t *out)
{
  Float32 msg;
  r2s_codec_out_t sink = {out, R2S_MAX_FRAME, 0u, 0u};
  uint8_t field = 0xFFu;

  msg.data = value;
  TEST_ASSERT_EQUAL_INT8(
        R2S_OK,
    r2s_codec_encode(&R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_FLOAT32, &msg, 0u, &sink, &field));
  return sink.len;
}

/* Starts the node, answers the walk for the bound action and connects. */
static void connect_resolved(r2s::Node & node)
{
  const uint8_t query[] = {0x01u, 0x00u};
  const uint8_t verdict[] = {0x03u, 0x00u, 0x00u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  node.spin_some();
  feed_host(8, 0, query, sizeof query);
  feed_host(8, 1, verdict, sizeof verdict);
  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_TRUE(node.connected());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_OK, r2s_actions_status(0));
}

/* covers: ACT-1, ACT-7 */
void test_action_registration_binds_the_table_and_walks(void)
{
  /* DECLARE index 0, the Fibonacci hash, type and action names. */
  const uint8_t query[] = {0x01u, 0x00u};
  const uint8_t declare[] = {0x02u, 0x00u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u,
    0x1au,
    't', 'e', 's', 't', '_', 'm', 's', 'g', 's', '/', 'a',
    'c', 't', 'i', 'o', 'n', '/', 'F', 'i', 'b', 'o', 'n',
    'a', 'c', 'c', 'i', 0x04u, 's', 'p', 'i', 'n'};
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  r2s_action_t entry;

  reset_calls();
  TEST_ASSERT_FALSE(r2s::action::registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_copy(0, &entry));
  TEST_ASSERT_EQUAL_STRING("test_msgs/action/Fibonacci", entry.type_name);
  TEST_ASSERT_EQUAL_STRING("spin", entry.action_name);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(s_action_hash, entry.type_hash, 8u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  fake_port_tx_clear();
  feed_host(8, 0, query, sizeof query);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 0, declare, sizeof declare);
}

/* covers: ACT-1, ACT-7 */
void test_action_static_array_and_name_registers(void)
{
  static const char node_name[] = "base_controller";
  static const char server_name[] = "spin";
  r2s::Node node(node_name);
  r2s::action::Server<Spin> fib(node, server_name, on_goal, on_cancel, on_accepted);
  r2s_action_t entry;

  reset_calls();
  TEST_ASSERT_FALSE(r2s::action::registration_error());
  TEST_ASSERT_FALSE(node.registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_copy(0, &entry));
  TEST_ASSERT_EQUAL_STRING("spin", entry.action_name);
  TEST_ASSERT_TRUE(fib.ok());
}

/* covers: ACT-3, ACT-8 */
void test_action_goal_accepted_runs_the_callbacks(void)
{
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal[4 + R2S_MAX_FRAME];
  const uint8_t ack[] = {0x08u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  uint16_t goal_len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  goal_len = pack_float(5.0f, goal_payload);
  goal[0] = 0x04u;
  goal[1] = 0x00u;
  goal[2] = 0x00u;
  goal[3] = 0x00u;
  for (i = 0u; i < goal_len; i++) {
    goal[4u + i] = goal_payload[i];
  }
  feed_host(8, 0, goal, (uint16_t)(4u + goal_len));
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, ack, sizeof ack);
  assert_tx(1, 8, 1, accepted, sizeof accepted);
  TEST_ASSERT_EQUAL_UINT8(1, s_goal_calls);
  TEST_ASSERT_TRUE(s_goal_seen.data == 5.0f);
  TEST_ASSERT_EQUAL_UINT8(1, s_accepted_calls);
  TEST_ASSERT_NOT_NULL(s_handle);
  TEST_ASSERT_TRUE(live_handle().get_goal().data == 5.0f);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-4, ACT-8 */
void test_action_goal_rejected_leaves_idle(void)
{
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal[4 + R2S_MAX_FRAME];
  const uint8_t rejected[] = {0x05u, 0x00u, 0x00u, 0x01u};
  uint16_t goal_len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  s_goal_decision = r2s::action::GoalResponse::REJECT;
  connect_resolved(node);
  fake_port_tx_clear();
  goal_len = pack_float(5.0f, goal_payload);
  goal[0] = 0x04u;
  goal[1] = 0x00u;
  goal[2] = 0x00u;
  goal[3] = 0x00u;
  for (i = 0u; i < goal_len; i++) {
    goal[4u + i] = goal_payload[i];
  }
  feed_host(8, 0, goal, (uint16_t)(4u + goal_len));
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 1, rejected, sizeof rejected);
  TEST_ASSERT_EQUAL_UINT8(0, s_accepted_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
}

/* covers: ACT-4, ACT-8 */
void test_action_second_goal_is_busy(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t host_ack[] = {0x08u, 0x00u};
  const uint8_t busy[] = {0x05u, 0x01u, 0x01u, 0x02u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, host_ack, sizeof host_ack);
  len = pack_float(6.0f, payload);
  frame[1] = 0x01u;
  frame[2] = 0x01u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 1, frame, (uint16_t)(4u + len));
  TEST_ASSERT_EQUAL_UINT8(1, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(3, 8, 2, busy, sizeof busy);
  TEST_ASSERT_TRUE(live_handle().get_goal().data == 5.0f);
}

/* covers: ACT-5, ACT-8 */
void test_action_cancel_accepted_then_canceled(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t cancel_ack[] = {0x08u, 0x01u};
  const uint8_t cancel_accepted[] = {0x07u, 0x01u, 0x00u, 0x00u};
  uint8_t result_payload[R2S_MAX_FRAME];
  uint8_t want[4 + R2S_MAX_FRAME];
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  Float32 result;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  feed_host(8, 1, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT8(1, s_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(3, 8, 2, cancel_accepted, sizeof cancel_accepted);
  TEST_ASSERT_TRUE(live_handle().is_canceling());
  feed_host(6, 1, cancel_ack, sizeof cancel_ack);
  fake_port_tx_clear();
  result.data = 3.0f;
  len = pack_float(3.0f, result_payload);
  want[0] = 0x09u;
  want[1] = 0x02u;
  want[2] = 0x00u;
  want[3] = 0x05u;
  for (i = 0u; i < len; i++) {
    want[4u + i] = result_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().canceled(result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_CANCELING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 3, want, (uint16_t)(4u + len));
}

/* covers: ACT-3, ACT-8 */
void test_action_feedback_and_succeed(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint8_t feedback_payload[R2S_MAX_FRAME];
  uint8_t feedback_want[3 + R2S_MAX_FRAME];
  uint8_t result_payload[R2S_MAX_FRAME];
  uint8_t result_want[4 + R2S_MAX_FRAME];
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  Float32 feedback;
  Float32 result;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  fake_port_tx_clear();
  feedback.data = 2.0f;
  len = pack_float(2.0f, feedback_payload);
  feedback_want[0] = 0x08u;
  feedback_want[1] = 0x00u;
  feedback_want[2] = 0x00u;
  for (i = 0u; i < len; i++) {
    feedback_want[3u + i] = feedback_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().publish_feedback(feedback));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, feedback_want, (uint16_t)(3u + len));
  result.data = 15.0f;
  len = pack_float(15.0f, result_payload);
  result_want[0] = 0x09u;
  result_want[1] = 0x01u;
  result_want[2] = 0x00u;
  result_want[3] = 0x04u;
  for (i = 0u; i < len; i++) {
    result_want[4u + i] = result_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().succeed(result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 3, result_want, (uint16_t)(4u + len));
}

/* Feedback and results share the channel's one scratch buffer, so a server
 * whose object holds no frame-sized array still answers. */
void test_action_server_holds_no_frame_sized_encode_buffer(void)
{
  TEST_ASSERT_TRUE_MESSAGE(
    sizeof(r2s::action::Server<Spin>) < (size_t)R2S_MAX_FRAME,
    "action Server must not hold a per-instance R2S_MAX_FRAME array");
}

/* covers: ACT-3, ACT-8 */
void test_action_two_servers_share_one_scratch_buffer(void)
{
  const uint8_t query0[] = {0x01u, 0x00u};
  const uint8_t query1[] = {0x01u, 0x01u};
  const uint8_t verdict0[] = {0x03u, 0x00u, 0x00u, 0x00u};
  const uint8_t verdict1[] = {0x03u, 0x00u, 0x01u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t goal_ack1[] = {0x08u, 0x01u};
  const uint8_t result_ack0[] = {0x08u, 0x02u};
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal0[4 + R2S_MAX_FRAME];
  uint8_t goal1[4 + R2S_MAX_FRAME];
  uint8_t feedback_payload[R2S_MAX_FRAME];
  uint8_t feedback0_want[3 + R2S_MAX_FRAME];
  uint8_t feedback1_want[3 + R2S_MAX_FRAME];
  uint8_t result_payload[R2S_MAX_FRAME];
  uint8_t result0_want[4 + R2S_MAX_FRAME];
  uint8_t result1_want[4 + R2S_MAX_FRAME];
  /* GOAL_RESP rel 0, goal 0, accepted. */
  const uint8_t accepted0[] = {0x05u, 0x00u, 0x00u, 0x00u};
  /* GOAL_RESP rel 1, goal 1, accepted. */
  const uint8_t accepted1[] = {0x05u, 0x01u, 0x01u, 0x00u};
  uint16_t len;
  uint16_t feedback0_len;
  uint16_t feedback1_len;
  uint16_t result0_len;
  uint16_t result1_len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  r2s::action::Server<Spin> fib2(node, "spin2", on_goal, on_cancel, on_accepted);
  r2s::action::ServerGoalHandle<Spin> *handle0 = NULL;
  r2s::action::ServerGoalHandle<Spin> *handle1 = NULL;
  Float32 feedback;
  Float32 result;

  reset_calls();
  node.spin_some();
  feed_host(8, 0, query0, sizeof query0);
  feed_host(8, 1, query1, sizeof query1);
  feed_host(8, 2, verdict0, sizeof verdict0);
  feed_host(8, 3, verdict1, sizeof verdict1);
  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_TRUE(node.connected());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_OK, r2s_actions_status(0));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_OK, r2s_actions_status(1));
  TEST_ASSERT_EQUAL_UINT8(2, r2s_actions_count());
  fake_port_tx_clear();
  /* One goal per server, both running at once: the goals live in the
   * servers, while every feedback and result passes the shared buffer. */
  len = pack_float(5.0f, goal_payload);
  goal0[0] = 0x04u;
  goal0[1] = 0x00u;
  goal0[2] = 0x00u;
  goal0[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    goal0[4u + i] = goal_payload[i];
  }
  feed_host(8, 2, goal0, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_NOT_NULL(s_handle);
  handle0 = s_handle;
  TEST_ASSERT_TRUE(handle0->get_goal().data == 5.0f);
  len = pack_float(7.0f, goal_payload);
  goal1[0] = 0x04u;
  goal1[1] = 0x01u;
  goal1[2] = 0x01u;
  goal1[3] = 0x01u;
  for (i = 0u; i < len; i++) {
    goal1[4u + i] = goal_payload[i];
  }
  feed_host(8, 3, goal1, (uint16_t)(4u + len));
  feed_host(6, 1, goal_ack1, sizeof goal_ack1);
  TEST_ASSERT_NOT_NULL(s_handle);
  handle1 = s_handle;
  TEST_ASSERT_TRUE(handle1->get_goal().data == 7.0f);
  TEST_ASSERT_EQUAL_UINT8(2, s_accepted_calls);
  feedback.data = 2.0f;
  feedback0_len = pack_float(2.0f, feedback_payload);
  feedback0_want[0] = 0x08u;
  feedback0_want[1] = 0x00u;
  feedback0_want[2] = 0x00u;
  for (i = 0u; i < feedback0_len; i++) {
    feedback0_want[3u + i] = feedback_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, handle0->publish_feedback(feedback));
  feedback.data = 3.0f;
  feedback1_len = pack_float(3.0f, feedback_payload);
  feedback1_want[0] = 0x08u;
  feedback1_want[1] = 0x01u;
  feedback1_want[2] = 0x01u;
  for (i = 0u; i < feedback1_len; i++) {
    feedback1_want[3u + i] = feedback_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, handle1->publish_feedback(feedback));
  result.data = 15.0f;
  result0_len = pack_float(15.0f, result_payload);
  result0_want[0] = 0x09u;
  result0_want[1] = 0x02u;
  result0_want[2] = 0x00u;
  result0_want[3] = 0x04u;
  for (i = 0u; i < result0_len; i++) {
    result0_want[4u + i] = result_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, handle0->succeed(result));
  /* The first RESULT still rides the reliable slot, so the second one
   * waits in the pending slot until this ack frees it. */
  feed_host(6, 2, result_ack0, sizeof result_ack0);
  result.data = 16.0f;
  result1_len = pack_float(16.0f, result_payload);
  result1_want[0] = 0x09u;
  result1_want[1] = 0x03u;
  result1_want[2] = 0x01u;
  result1_want[3] = 0x04u;
  for (i = 0u; i < result1_len; i++) {
    result1_want[4u + i] = result_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, handle1->succeed(result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(1));
  TEST_ASSERT_EQUAL_UINT16(8, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 2, accepted0, sizeof accepted0);
  assert_tx(2, 6, 1, goal_ack1, sizeof goal_ack1);
  assert_tx(3, 8, 3, accepted1, sizeof accepted1);
  assert_tx(4, 8, 4, feedback0_want, (uint16_t)(3u + feedback0_len));
  assert_tx(5, 8, 5, feedback1_want, (uint16_t)(3u + feedback1_len));
  assert_tx(6, 8, 6, result0_want, (uint16_t)(4u + result0_len));
  assert_tx(7, 8, 7, result1_want, (uint16_t)(4u + result1_len));
}

/* covers: ACT-6, ACT-8 */
void test_action_abort_reports_aborted(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint8_t result_payload[R2S_MAX_FRAME];
  uint8_t want[4 + R2S_MAX_FRAME];
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  Float32 result;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  fake_port_tx_clear();
  result.data = 0.0f;
  len = pack_float(0.0f, result_payload);
  want[0] = 0x09u;
  want[1] = 0x01u;
  want[2] = 0x00u;
  want[3] = 0x06u;
  for (i = 0u; i < len; i++) {
    want[4u + i] = result_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().abort(result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, want, (uint16_t)(4u + len));
}

/* covers: ACT-8, ACT-9 */
void test_action_handle_calls_fail_without_a_running_goal(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t result_ack[] = {0x08u, 0x01u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  Float32 message;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  message.data = 1.0f;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().succeed(message));
  feed_host(6, 1, result_ack, sizeof result_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, live_handle().publish_feedback(message));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, live_handle().succeed(message));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-8 */
void test_action_static_rows_declare_and_run(void)
{
#define TEST_ACTIONS(X) X(Spin, static_fib, node, "spin", on_goal, on_cancel, on_accepted)
  r2s::Node node("base_controller");

  reset_calls();
  TEST_ACTIONS(R2S_ACTION_X_SERVER);
  connect_resolved(node);
  TEST_ASSERT_FALSE(r2s::action::registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
  TEST_ASSERT_TRUE(static_fib.ok());
}

void test_action_destroyed_server_before_spin_ignores_its_goal(void)
{
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal[4 + R2S_MAX_FRAME];
  uint16_t goal_len;
  uint16_t i;
  r2s::Node node("base_controller");
  {
    r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  }

  TEST_ASSERT_FALSE(r2s::action::registration_error());
  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  goal_len = pack_float(5.0f, goal_payload);
  goal[0] = 0x04u;
  goal[1] = 0x00u;
  goal[2] = 0x00u;
  goal[3] = 0x00u;
  for (i = 0u; i < goal_len; i++) {
    goal[4u + i] = goal_payload[i];
  }
  feed_host(8, 0, goal, (uint16_t)(4u + goal_len));
  TEST_ASSERT_EQUAL_UINT8(0, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, s_accepted_calls);
}

void test_action_destroyed_server_leaves_its_sibling_running(void)
{
  const uint8_t query0[] = {0x01u, 0x00u};
  const uint8_t query1[] = {0x01u, 0x01u};
  const uint8_t verdict0[] = {0x03u, 0x00u, 0x00u, 0x00u};
  const uint8_t verdict1[] = {0x03u, 0x00u, 0x01u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t live[4 + R2S_MAX_FRAME];
  uint8_t dead[4 + R2S_MAX_FRAME];
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  {
    r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  }
  r2s::action::Server<Spin> fib2(node, "spin2", on_goal, on_cancel, on_accepted);

  TEST_ASSERT_FALSE(r2s::action::registration_error());
  reset_calls();
  node.spin_some();
  feed_host(8, 0, query0, sizeof query0);
  feed_host(8, 1, query1, sizeof query1);
  feed_host(8, 2, verdict0, sizeof verdict0);
  feed_host(8, 3, verdict1, sizeof verdict1);
  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_TRUE(node.connected());
  fake_port_tx_clear();
  len = pack_float(5.0f, goal_payload);
  /* GOAL rel 0, goal 0, index 1. */
  live[0] = 0x04u;
  live[1] = 0x00u;
  live[2] = 0x00u;
  live[3] = 0x01u;
  for (i = 0u; i < len; i++) {
    live[4u + i] = goal_payload[i];
  }
  feed_host(8, 2, live, (uint16_t)(4u + len));
  TEST_ASSERT_EQUAL_UINT8(1, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_accepted_calls);
  reset_calls();
  len = pack_float(6.0f, goal_payload);
  /* GOAL rel 1, goal 1, index 0. */
  dead[0] = 0x04u;
  dead[1] = 0x01u;
  dead[2] = 0x01u;
  dead[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    dead[4u + i] = goal_payload[i];
  }
  feed_host(8, 3, dead, (uint16_t)(4u + len));
  TEST_ASSERT_EQUAL_UINT8(0, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, s_accepted_calls);
}

void test_action_register_after_the_first_spin_is_refused(void)
{
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  node.spin_some();
  TEST_ASSERT_FALSE(r2s::action::registration_error());
  {
    r2s::action::Server<Spin> late(node, "spin2", on_goal, on_cancel, on_accepted);

    TEST_ASSERT_FALSE(late.ok());
  }
  TEST_ASSERT_TRUE(r2s::action::registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
}

void test_action_late_registration_leaves_the_running_goal_executing(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  {
    r2s::action::Server<Spin> late(node, "spin2", on_goal, on_cancel, on_accepted);

    TEST_ASSERT_FALSE(late.ok());
  }
  TEST_ASSERT_TRUE(r2s::action::registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

void test_action_destroyed_server_after_spin_sets_the_error(void)
{
  r2s::Node node("base_controller");
  {
    r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

    node.spin_some();
  }
  TEST_ASSERT_TRUE(r2s::action::registration_error());
}

/* covers: ACT-8, ACT-9 */
void test_action_handle_is_active_only_while_the_goal_runs(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);
  Float32 message;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_NOT_NULL(s_handle);
  TEST_ASSERT_TRUE(live_handle().is_active());
  message.data = 1.0f;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().succeed(message));
  TEST_ASSERT_FALSE(live_handle().is_active());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, live_handle().publish_feedback(message));
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
}

/* covers: ACT-8, ACT-9 */
void test_action_abort_never_fires_lost(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  Float32 message;

  reset_calls();
  fib.on_lost(on_lost);
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_TRUE(live_handle().is_active());
  message.data = 1.0f;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().abort(message));
  TEST_ASSERT_FALSE(live_handle().is_active());
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
}

/* covers: ACT-8, ACT-9 */
void test_action_canceled_goal_never_fires_lost(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  Float32 message;

  reset_calls();
  fib.on_lost(on_lost);
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_TRUE(live_handle().is_active());
  feed_host(8, 1, cancel, sizeof cancel);
  TEST_ASSERT_TRUE(live_handle().is_canceling());
  message.data = 1.0f;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().canceled(message));
  TEST_ASSERT_FALSE(live_handle().is_active());
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
}

/* covers: ACT-8, ACT-9 */
void test_action_reset_drops_the_goal_and_fires_lost_once(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_TRUE(live_handle().is_active());
  r2s_test_reset();
  node.spin_some();
  TEST_ASSERT_FALSE(node.connected());
  TEST_ASSERT_FALSE(live_handle().is_active());
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
}

/* covers: ACT-8, ACT-9 */
void test_action_link_loss_drops_the_goal_and_fires_lost_once(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);
  Float32 message;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_NOT_NULL(s_handle);
  TEST_ASSERT_TRUE(live_handle().is_active());
  r2s_session_test_link_timeout();
  node.spin_some();
  TEST_ASSERT_FALSE(node.connected());
  TEST_ASSERT_FALSE(live_handle().is_active());
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
  message.data = 1.0f;
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED, live_handle().publish_feedback(message));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED, live_handle().succeed(message));
}

/* covers: ACT-8, ACT-9 */
void test_action_new_goal_after_reconnect_runs_alone(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);
  Float32 feedback;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_TRUE(live_handle().is_active());
  r2s_session_test_link_timeout();
  node.spin_some();
  TEST_ASSERT_FALSE(live_handle().is_active());
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(7.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x01u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_EQUAL_UINT8(2, s_accepted_calls);
  TEST_ASSERT_NOT_NULL(s_handle);
  TEST_ASSERT_TRUE(live_handle().is_active());
  TEST_ASSERT_TRUE(live_handle().get_goal().data == 7.0f);
  feedback.data = 2.0f;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().publish_feedback(feedback));
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
}

/* A spin from inside a lost callback refuses: the pump holds the dispatch
 * flag across the server's lost callback, so a nested spin returns at
 * once instead of re-entering the pump. */
void test_action_spin_from_a_lost_callback_dispatches_nothing_twice(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost_spinning);

  s_lost_spinning_calls = 0u;
  s_lost_saw_dispatch = false;
  s_lost_node = &node;
  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_TRUE(live_handle().is_active());
  r2s_test_reset();
  node.spin_some();
  TEST_ASSERT_FALSE(node.connected());
  TEST_ASSERT_FALSE(live_handle().is_active());
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_spinning_calls);
  TEST_ASSERT_TRUE(s_lost_saw_dispatch);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_spinning_calls);
}

/* covers: ACT-3, ACT-8 */
void test_action_goal_with_trailing_bytes_is_rejected(void)
{
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t rejected[] = {0x05u, 0x00u, 0x00u, 0x01u};
  uint16_t goal_len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  /* A trailing byte past the Float32 goal breaks an encoding rule, so the
   * dispatch rejects the goal without running the callback. */
  goal_len = pack_float(5.0f, goal_payload);
  goal[0] = 0x04u;
  goal[1] = 0x00u;
  goal[2] = 0x00u;
  goal[3] = 0x00u;
  for (i = 0u; i < goal_len; i++) {
    goal[4u + i] = goal_payload[i];
  }
  goal[4u + goal_len] = 0xFFu;
  feed_host(8, 0, goal, (uint16_t)(5u + goal_len));
  TEST_ASSERT_EQUAL_UINT8(0, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, s_accepted_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 1, rejected, sizeof rejected);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
}

/* covers: ACT-3, ACT-8 */
void test_action_second_goal_answer_waits_behind_the_first(void)
{
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal[4 + R2S_MAX_FRAME];
  const uint8_t query[] = {0x01u, 0x00u};
  const uint8_t query1[] = {0x01u, 0x01u};
  const uint8_t verdict0[] = {0x03u, 0x00u, 0x00u, 0x00u};
  const uint8_t verdict1[] = {0x03u, 0x00u, 0x01u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t goal_ack1[] = {0x08u, 0x01u};
  /* GOAL_RESP rel 1, goal 1, accepted: staged behind the first answer,
   * sent once the host acks that one. */
  const uint8_t accepted1[] = {0x05u, 0x01u, 0x01u, 0x00u};
  uint16_t goal_len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  r2s::action::Server<Spin> fib2(node, "spin2", on_goal, on_cancel, on_accepted);

  reset_calls();
  node.spin_some();
  feed_host(8, 0, query, sizeof query);
  feed_host(8, 1, verdict0, sizeof verdict0);
  feed_host(8, 2, query1, sizeof query1);
  feed_host(8, 3, verdict1, sizeof verdict1);
  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_TRUE(node.connected());
  fake_port_tx_clear();
  goal_len = pack_float(5.0f, goal_payload);
  goal[0] = 0x04u;
  goal[1] = 0x00u;
  goal[2] = 0x00u;
  goal[3] = 0x00u;
  for (i = 0u; i < goal_len; i++) {
    goal[4u + i] = goal_payload[i];
  }
  feed_host(8, 0, goal, (uint16_t)(4u + goal_len));
  /* The second server is idle, so its goal dispatches too: both callbacks
   * run, the first answer sends at once and the second stages behind it. */
  goal[1] = 0x01u;
  goal[2] = 0x01u;
  goal[3] = 0x01u;
  feed_host(8, 1, goal, (uint16_t)(4u + goal_len));
  TEST_ASSERT_EQUAL_UINT8(2, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(2, s_accepted_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(1));
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 2, accepted, sizeof accepted);
  assert_tx(2, 6, 1, goal_ack1, sizeof goal_ack1);
  /* The host ack of the first answer frees it, and the staged one follows
   * on the next rel of the channel. */
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(3, 8, 3, accepted1, sizeof accepted1);
}

/* covers: ACT-5, ACT-8 */
void test_action_cancel_rejected_leaves_the_goal_running(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t cancel_ack[] = {0x08u, 0x01u};
  const uint8_t cancel_rejected[] = {0x07u, 0x01u, 0x00u, 0x01u};
  uint8_t result_payload[R2S_MAX_FRAME];
  uint8_t want[4 + R2S_MAX_FRAME];
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  Float32 result;

  reset_calls();
  s_cancel_decision = r2s::action::CancelResponse::REJECT;
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  feed_host(8, 1, cancel, sizeof cancel);
  feed_host(6, 1, cancel_ack, sizeof cancel_ack);
  TEST_ASSERT_EQUAL_UINT8(1, s_cancel_calls);
  TEST_ASSERT_TRUE(live_handle().is_active());
  TEST_ASSERT_FALSE(live_handle().is_canceling());
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 1, accepted, sizeof accepted);
  assert_tx(2, 6, 1, cancel_ack, sizeof cancel_ack);
  assert_tx(3, 8, 2, cancel_rejected, sizeof cancel_rejected);
  fake_port_tx_clear();
  result.data = 3.0f;
  len = pack_float(3.0f, result_payload);
  want[0] = 0x09u;
  want[1] = 0x02u;
  want[2] = 0x00u;
  want[3] = 0x04u;
  for (i = 0u; i < len; i++) {
    want[4u + i] = result_payload[i];
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().succeed(result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 3, want, (uint16_t)(4u + len));
}

/* covers: ACT-5, ACT-8 */
void test_action_cancel_answer_fails_silently_when_wedged(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t cancel_ack[] = {0x08u, 0x01u};
  /* CANCEL_RESP rel 1, goal 0, accepted: staged behind the accepted goal
   * answer, sent once the host acks that one. */
  const uint8_t cancel_accepted[] = {0x07u, 0x01u, 0x00u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  /* The accepted answer goes out unacked, so the cancel answer stages
   * behind it: the callback runs, but the answer waits for the host ack.
   * The ack then frees the first answer and the staged one follows. */
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(8, 1, cancel, sizeof cancel);
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_EQUAL_UINT8(1, s_cancel_calls);
  TEST_ASSERT_TRUE(live_handle().is_active());
  TEST_ASSERT_TRUE(live_handle().is_canceling());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_CANCELING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 1, accepted, sizeof accepted);
  assert_tx(2, 6, 1, cancel_ack, sizeof cancel_ack);
  assert_tx(3, 8, 2, cancel_accepted, sizeof cancel_accepted);
}

/* covers: ACT-8, ACT-9 */
void test_action_dropped_goal_without_a_lost_callback_clears_silently(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_TRUE(live_handle().is_active());
  /* The link drops with no lost callback installed: the pump clears the
   * watch without firing one. */
  r2s_test_reset();
  node.spin_some();
  TEST_ASSERT_FALSE(live_handle().is_active());
  node.spin_some();
  TEST_ASSERT_FALSE(live_handle().is_active());
}

/* covers: ACT-3, ACT-8 */
void test_action_goal_for_an_unknown_index_is_rejected(void)
{
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  /* GOAL_RESP rel 0, goal 0, unknown action: index 5 is past the table. */
  const uint8_t rejected[] = {0x05u, 0x00u, 0x00u, 0x03u};
  uint16_t goal_len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  goal_len = pack_float(5.0f, goal_payload);
  goal[0] = 0x04u;
  goal[1] = 0x00u;
  goal[2] = 0x00u;
  goal[3] = 0x05u;
  for (i = 0u; i < goal_len; i++) {
    goal[4u + i] = goal_payload[i];
  }
  /* The goal names an index past the table, so the core refuses it before
   * any dispatch runs. */
  feed_host(8, 0, goal, (uint16_t)(4u + goal_len));
  TEST_ASSERT_EQUAL_UINT8(0, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 1, rejected, sizeof rejected);
}

/* covers: ACT-5, ACT-8 */
void test_action_cancel_for_a_dead_server_is_rejected(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t cancel_ack[] = {0x08u, 0x01u};
  /* CANCEL_RESP rel 1, goal 0, rejected: the server died after accepting. */
  const uint8_t cancel_rejected[] = {0x07u, 0x01u, 0x00u, 0x01u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");

  reset_calls();
  {
    r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

    connect_resolved(node);
    fake_port_tx_clear();
    len = pack_float(5.0f, payload);
    frame[0] = 0x04u;
    frame[1] = 0x00u;
    frame[2] = 0x00u;
    frame[3] = 0x00u;
    for (i = 0u; i < len; i++) {
      frame[4u + i] = payload[i];
    }
    feed_host(8, 0, frame, (uint16_t)(4u + len));
    feed_host(6, 0, goal_ack, sizeof goal_ack);
    TEST_ASSERT_EQUAL_UINT8(1, s_goal_calls);
    TEST_ASSERT_EQUAL_UINT8(1, s_accepted_calls);
  }
  /* The registration died with the server, so the cancel for its running
   * goal is rejected without running a callback. */
  feed_host(8, 1, cancel, sizeof cancel);
  feed_host(6, 1, cancel_ack, sizeof cancel_ack);
  TEST_ASSERT_EQUAL_UINT8(0, s_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 1, accepted, sizeof accepted);
  assert_tx(2, 6, 1, cancel_ack, sizeof cancel_ack);
  assert_tx(3, 8, 2, cancel_rejected, sizeof cancel_rejected);
}

/* covers: ACT-1 */
void test_action_destroyed_server_with_a_running_goal_clears_the_watch(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");

  reset_calls();
  {
    r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);

    connect_resolved(node);
    fake_port_tx_clear();
    len = pack_float(5.0f, payload);
    frame[0] = 0x04u;
    frame[1] = 0x00u;
    frame[2] = 0x00u;
    frame[3] = 0x00u;
    for (i = 0u; i < len; i++) {
      frame[4u + i] = payload[i];
    }
    feed_host(8, 0, frame, (uint16_t)(4u + len));
    feed_host(6, 0, goal_ack, sizeof goal_ack);
    TEST_ASSERT_TRUE(live_handle().is_active());
    /* A spin with the goal still running reaches the already-watched goal
     * and leaves it alone. */
    node.spin_some();
    TEST_ASSERT_TRUE(live_handle().is_active());
    TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
    TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
    assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
    assert_tx(1, 8, 1, accepted, sizeof accepted);
  }
  /* The server died with the goal still watching it: the pump clears the
   * dead registration without firing the lost callback. */
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
}

/* covers: ACT-9 */
void test_action_mismatched_watch_fires_lost(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_TRUE(live_handle().is_active());
  /* A watch for a seq the core never ran cannot match the running goal:
   * the pump drops it and fires lost. */
  r2s::action::detail::note_accepted(0u, 9u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
}

/* covers: ACT-1 */
void test_action_seam_refusals_are_silent(void)
{
  static uint8_t hash[8] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u};
  static uint8_t record;
  const uint8_t *const type_hash = hash;

  reset_calls();
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, NULL, "test", type_hash, &record, &action_null_goal,
      &action_null_cancel));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, "spin", NULL, type_hash, &record, &action_null_goal,
      &action_null_cancel));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, "spin", "test", NULL, &record, &action_null_goal,
      &action_null_cancel));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, "spin", "test", type_hash, NULL, &action_null_goal,
      &action_null_cancel));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, "spin", "test", type_hash, &record, NULL,
      &action_null_cancel));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, "spin", "test", type_hash, &record,
    &action_null_goal,
      NULL));
  r2s::action::detail::unregister_server(0xFFu);
  r2s::action::detail::note_accepted(0xFFu, 0u);
  r2s::action::detail::note_terminal(0xFFu, 0u);
  /* A terminal for an unwatched goal and one for a stale seq both clear
   * nothing and fire nothing; the matching one clears the watch. */
  r2s::action::detail::note_terminal(0u, 6u);
  r2s::action::detail::note_accepted(0u, 5u);
  r2s::action::detail::note_terminal(0u, 6u);
  r2s::action::detail::note_terminal(0u, 5u);
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
  TEST_ASSERT_TRUE(r2s::action::registration_error());
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_count());
}

/* covers: ACT-3, ACT-8 */
void test_action_direct_dispatch_for_a_dead_server_answers_rejected(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  /* GOAL_RESP rel 0, goal 7, rejected: the dead server cannot run it. */
  const uint8_t rejected[] = {0x05u, 0x00u, 0x07u, 0x01u};
  uint16_t len;
  r2s::Node node("base_controller");

  reset_calls();
  {
    r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  }
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  /* The registration died with the server, so the goal for its index is
   * refused without running a callback. */
  r2s_action_on_goal(0u, 7u, payload, len);
  TEST_ASSERT_EQUAL_UINT8(0, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 1, rejected, sizeof rejected);
  /* An index past the table never reaches the core: silence, no crash. */
  r2s_action_on_goal(9u, 7u, payload, len);
  r2s_action_on_cancel(9u, 7u);
  TEST_ASSERT_EQUAL_UINT8(0, s_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, s_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

void test_action_node_reports_an_action_refusal(void)
{
  r2s::Node node("base_controller");
  r2s::Publisher<Float32> battery_pub(node, "battery");

  reset_calls();
  node.spin_some();
  TEST_ASSERT_FALSE(node.registration_error());
  {
    r2s::action::Server<Spin> late(node, "spin2", on_goal, on_cancel, on_accepted);

    TEST_ASSERT_FALSE(late.ok());
  }
  /* The topics registered cleanly, so only the action refusal shows, and
   * the node carries it while the topic flag stays clear. */
  TEST_ASSERT_TRUE(node.registration_error());
  TEST_ASSERT_FALSE(r2s::detail::registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_topic_count());
}

void test_action_second_node_server_is_refused(void)
{
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);
  r2s::Node other("other_controller");
  r2s::action::Server<Spin> late(other, "spin2", on_goal, on_cancel, on_accepted);

  reset_calls();
  TEST_ASSERT_TRUE(fib.ok());
  TEST_ASSERT_FALSE(late.ok());
  TEST_ASSERT_TRUE(other.registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
}

/* covers: ACT-1 */
void test_action_full_table_refuses_one_more(void)
{
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> a0(node, "a00", on_goal, on_cancel, on_accepted);
  r2s::action::Server<Spin> a1(node, "a01", on_goal, on_cancel, on_accepted);
  r2s::action::Server<Spin> a2(node, "a02", on_goal, on_cancel, on_accepted);
  r2s::action::Server<Spin> a3(node, "a03", on_goal, on_cancel, on_accepted);

  reset_calls();
  TEST_ASSERT_FALSE(r2s::action::registration_error());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACTION_MAX_COUNT, r2s_actions_count());
  {
    r2s::action::Server<Spin> overflow(node, "overflow", on_goal, on_cancel, on_accepted);

    TEST_ASSERT_FALSE(overflow.ok());
  }
  TEST_ASSERT_TRUE(r2s::action::registration_error());
}

/* covers: ACT-2 */
void test_action_register_with_a_null_name_is_refused(void)
{
  r2s::Node node("base_controller");
  /* The escape hatch carries the null past the deleted plain-pointer
   * overload, so the refusal still happens at run time. */
  r2s::action::Server<Spin> nameless(
    node, r2s::static_name(NULL), on_goal, on_cancel, on_accepted);

  reset_calls();
  TEST_ASSERT_FALSE(nameless.ok());
  TEST_ASSERT_TRUE(r2s::action::registration_error());
}

/* covers: ACT-2 */
void test_action_register_with_an_oversize_name_is_refused(void)
{
  static char long_name[R2S_MAX_FRAME];

  (void)memset(long_name, 'a', sizeof long_name - 1u);
  long_name[sizeof long_name - 1u] = '\0';
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> oversize(node, long_name, on_goal, on_cancel, on_accepted);

  reset_calls();
  TEST_ASSERT_FALSE(oversize.ok());
  TEST_ASSERT_TRUE(r2s::action::registration_error());
}

/* The C++ registry beside the core table: the full-table test reads the
 * first record to prove a refused registration wrote nothing past it. */
extern "C" void *r2s_action_servers[];

/* covers: ACT-1 */
void test_action_server_null_record_leaves_no_registration(void)
{
  static uint8_t hash[8] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u};

  /* A null record refuses on its own clause and admits no half-registered
   * server into the table. */
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, "spin", "test", hash, NULL, &action_null_goal,
      &action_null_cancel));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_count());
  TEST_ASSERT_TRUE(r2s::action::registration_error());
}

/* covers: ACT-1 */
void test_action_full_table_leaves_the_records_alone(void)
{
  static uint8_t hash[8] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u};
  static uint8_t record;
  static char name[4][8];
  void *first = NULL;
  uint8_t i;

  for (i = 0u; i < R2S_ACTION_MAX_COUNT; i++) {
    (void)snprintf(name[i], sizeof name[i], "a%u", i);
    TEST_ASSERT_EQUAL_UINT8(i,
      r2s::action::detail::register_server(NULL, name[i], "test", hash, &record, &action_null_goal,
        &action_null_cancel));
  }
  first = r2s_action_servers[0];
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::action::detail::register_server(NULL, "overflow", "test", hash, &record, &action_null_goal,
      &action_null_cancel));
  /* The refusal binds nothing past the table: the first record still names
   * the server it registered. */
  TEST_ASSERT_EQUAL_PTR(first, r2s_action_servers[0]);
  TEST_ASSERT_TRUE(r2s::action::registration_error());
}

/* covers: ACT-1 */
void test_action_unregister_at_the_count_is_ignored(void)
{
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  TEST_ASSERT_TRUE(fib.ok());
  node.spin_some();
  TEST_ASSERT_FALSE(r2s::action::registration_error());
  /* The count is past every live index, so clearing it must change
   * nothing and set no error. */
  r2s::action::detail::unregister_server(r2s_actions_count());
  TEST_ASSERT_FALSE(r2s::action::registration_error());
}

/* covers: ACT-7 */
void test_action_register_copies_the_full_type_hash(void)
{
  static const uint8_t hash[9] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u, 0x00u};
  static const uint8_t hash_alt[9] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u,
    0xFFu};
  r2s::Node node("base_controller");
  uint8_t first = 0xFFu;
  uint8_t second = 0xFFu;

  /* The hash opens the entry, so an overlong copy lands in the name
   * pointer: one of the two ninth bytes differs from its low byte. */
  {
    r2s_action_t probe_entry;
    static const uint8_t probe_hash[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u};
    r2s_action_t probe_table[1];
    for (uint8_t b = 0u; b < 8u; b++) {
      probe_entry.type_hash[b] = probe_hash[b];
    }
    probe_entry.type_name = "test";
    probe_entry.action_name = "spin";
    probe_table[0] = probe_entry;
    (void)r2s_actions_configure_ram(probe_table, 1u);
    r2s_action_test_reset();
  }
  TEST_ASSERT_EQUAL_UINT8(0u,
    r2s::action::detail::register_server(NULL, "spin", "test", hash, &first, &action_null_goal,
      &action_null_cancel));
  TEST_ASSERT_EQUAL_UINT8(1u,
    r2s::action::detail::register_server(NULL, "spin2", "test", hash_alt, &second,
      &action_null_goal, &action_null_cancel));
  TEST_ASSERT_EQUAL_PTR("test", r2s_actions_get(0)->type_name);
  TEST_ASSERT_EQUAL_PTR("test", r2s_actions_get(1)->type_name);
}

/* covers: ACT-8 */
void test_action_succeeded_goal_never_fires_lost(void)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);
  Float32 message;

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = 0x00u;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_NOT_NULL(s_handle);
  message.data = 1.0f;
  TEST_ASSERT_EQUAL_INT8(R2S_OK, live_handle().succeed(message));
  /* The terminal call unwatches the goal, so dropping the link after the
   * answer leaves no lost callback to fire. */
  r2s_test_reset();
  node.spin_some();
  TEST_ASSERT_FALSE(node.connected());
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
}

/* covers: ACT-1 */
void test_action_destroyed_server_after_spin_reports_the_error(void)
{
  r2s::Node node("base_controller");

  {
    r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

    node.spin_some();
  }
  TEST_ASSERT_TRUE(r2s::action::registration_error());
}

/* covers: ACT-5 */
void test_action_decode_error_counts_the_refused_frame(void)
{
  uint8_t goal_payload[R2S_MAX_FRAME];
  uint8_t goal[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t rejected[] = {0x05u, 0x00u, 0x00u, 0x01u};
  uint16_t goal_len;
  uint16_t i;
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  /* A trailing byte past the Float32 goal breaks an encoding rule, so the
   * dispatch rejects the goal without running the callback. */
  goal_len = pack_float(5.0f, goal_payload);
  goal[0] = 0x04u;
  goal[1] = 0x00u;
  goal[2] = 0x00u;
  goal[3] = 0x00u;
  for (i = 0u; i < goal_len; i++) {
    goal[4u + i] = goal_payload[i];
  }
  goal[4u + goal_len] = 0xFFu;
  {
    /* The feed drives the exchange inline, so the refused goal is already
     * answered before the spin: one drop, an ack and a rejection. */
    const uint16_t pre_drops = r2s_framer_counters()->dropped_frames;

    feed_host(8, 0, goal, (uint16_t)(5u + goal_len));
    TEST_ASSERT_EQUAL_UINT8(0, s_goal_calls);
    TEST_ASSERT_EQUAL_UINT8(0, s_accepted_calls);
    TEST_ASSERT_EQUAL_UINT16(pre_drops + 1u, r2s_framer_counters()->dropped_frames);
    TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
    assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
    assert_tx(1, 8, 1, rejected, sizeof rejected);

    /* The spin finds nothing new: no second count, no new frame. */
    node.spin_some();
    TEST_ASSERT_EQUAL_UINT16(pre_drops + 1u, r2s_framer_counters()->dropped_frames);
    TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  }
}

/* covers: ACT-4, ERR-2 */
void test_action_goal_over_its_bound_is_rejected_and_reported(void)
{
  /* GOAL rel 0, goal 0, index 0: nine characters against a bound of eight. */
  const uint8_t overlong[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x09u,
    '1', '2', '3', '4', '5', '6', '7', '8', '9'};
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t rejected[] = {0x05u, 0x00u, 0x00u, 0x01u};
  /* Bound error on the actions channel, one occurrence, action index 0. */
  const uint8_t report[] = {0x01u, 8u, 0x01u, 0x00u, 0x00u};
  uint16_t drops_before;
  r2s::Node node("base_controller");
  r2s::action::Server<Say> say(node, "say", on_say_goal, on_say_cancel, on_say_accepted);

  s_say_goal_calls = 0u;
  s_say_accepted_calls = 0u;
  connect_resolved(node);
  fake_port_tx_clear();
  drops_before = r2s_framer_counters()->dropped_frames;
  feed_host(8, 0, overlong, sizeof overlong);
  TEST_ASSERT_EQUAL_UINT8(0, s_say_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, s_say_accepted_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(drops_before + 1u, r2s_framer_counters()->dropped_frames);
  /* The report leaves at once, ahead of the queued rejection, which the
   * next spin sends once the transmit budget is fresh. */
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 5, 0, report, sizeof report);
  assert_tx(2, 8, 1, rejected, sizeof rejected);
}

/* covers: ACT-3, ACT-5 */
void test_action_goal_at_its_bound_runs_cancels_and_reports_lost(void)
{
  /* GOAL rel 0, goal 0, index 0: exactly the eight characters allowed. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x08u,
    '1', '2', '3', '4', '5', '6', '7', '8'};
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;
  r2s::Node node("base_controller");
  r2s::action::Server<Say> say(node, "say", on_say_goal, on_say_cancel, on_say_accepted,
    on_say_lost);

  s_say_goal_calls = 0u;
  s_say_accepted_calls = 0u;
  s_say_lost_calls = 0u;
  s_say_handle = NULL;
  connect_resolved(node);
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(1, s_say_goal_calls);
  TEST_ASSERT_EQUAL_STRING("12345678", s_say_goal_seen.data);
  TEST_ASSERT_EQUAL_UINT8(1, s_say_accepted_calls);
  TEST_ASSERT_NOT_NULL(s_say_handle);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(drops_before, r2s_framer_counters()->dropped_frames);
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_FALSE(s_say_handle->is_canceling());
  feed_host(8, 1, cancel, sizeof cancel);
  TEST_ASSERT_TRUE(s_say_handle->is_canceling());
  /* The reset drops the goal, so the pump reports it lost, once. */
  r2s_test_reset();
  node.spin_some();
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_say_lost_calls);
  TEST_ASSERT_FALSE(s_say_handle->is_canceling());
}

/* covers: ACT-4 */
void test_action_string_goal_with_trailing_bytes_reports_no_bound(void)
{
  /* GOAL rel 0, goal 0, index 0: "hi" and one byte past its end. */
  const uint8_t trailing[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x02u, 'h', 'i', 0xFFu};
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t rejected[] = {0x05u, 0x00u, 0x00u, 0x01u};
  r2s::Node node("base_controller");
  r2s::action::Server<Say> say(node, "say", on_say_goal, on_say_cancel, on_say_accepted);

  s_say_goal_calls = 0u;
  connect_resolved(node);
  fake_port_tx_clear();
  feed_host(8, 0, trailing, sizeof trailing);
  node.spin_some();
  /* A broken encoding is no bound violation: it is rejected unreported. */
  TEST_ASSERT_EQUAL_UINT8(0, s_say_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, goal_ack, sizeof goal_ack);
  assert_tx(1, 8, 1, rejected, sizeof rejected);
}

/* Feeds one accepted goal with the given sequence and leaves it running. */
static void feed_running_goal(uint8_t goal_seq)
{
  uint8_t payload[R2S_MAX_FRAME];
  uint8_t frame[4 + R2S_MAX_FRAME];
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  uint16_t len;
  uint16_t i;

  len = pack_float(5.0f, payload);
  frame[0] = 0x04u;
  frame[1] = 0x00u;
  frame[2] = goal_seq;
  frame[3] = 0x00u;
  for (i = 0u; i < len; i++) {
    frame[4u + i] = payload[i];
  }
  feed_host(8, 0, frame, (uint16_t)(4u + len));
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  TEST_ASSERT_NOT_NULL(s_handle);
  TEST_ASSERT_TRUE(live_handle().is_active());
}

/* covers: ACT-9 */
void test_action_lost_callback_past_the_table_is_ignored(void)
{
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  feed_running_goal(0u);
  /* Past the table there is no server to arm: the call must change
   * nothing, so the watched goal still fires exactly once. */
  r2s::action::detail::set_lost_callback(R2S_ACTION_MAX_COUNT, NULL, NULL);
  r2s_test_reset();
  node.spin_some();
  TEST_ASSERT_FALSE(node.connected());
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_lost_calls);
}

/* covers: ACT-9 */
void test_action_watch_past_the_table_watches_nothing(void)
{
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  feed_running_goal(5u);
  /* Past the table there is no watch to set: the running goal keeps its
   * own sequence, so the pump still sees it running and stays silent. */
  r2s::action::detail::note_accepted(R2S_ACTION_MAX_COUNT, 9u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
}

/* covers: ACT-9 */
void test_action_terminal_past_the_table_clears_nothing(void)
{
  r2s::Node node("base_controller");
  r2s::action::Server<Spin> fib(node, "spin", on_goal, on_cancel, on_accepted, on_lost);

  reset_calls();
  connect_resolved(node);
  fake_port_tx_clear();
  feed_running_goal(5u);
  /* Past the table there is no watch to clear: the running goal keeps its
   * own sequence, so the pump still sees it running and stays silent. */
  r2s::action::detail::note_terminal(R2S_ACTION_MAX_COUNT, 0u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_lost_calls);
}

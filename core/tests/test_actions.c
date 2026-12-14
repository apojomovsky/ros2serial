// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Actions on the MCU: the announced table, the walk answers, the one-goal
 * state machine and the reliable exchange (spec/protocol.md, section 7.9).
 * The upcalls below stand in for the C++ layer: each test names the
 * decision the layer would return. */

#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_actions.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "r2s/r2s_varint.h"
#include "unity.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

static uint8_t wire[WIRE_MAX];

static const r2s_topic_t one_topic[] = {
  {0x10u, 0x00u, {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u}, "std_msgs/msg/Float32",
    "float"},
};

/* The announced Fibonacci action, with the hash the frame vectors carry. */
static const r2s_action_t one_action[] = {
  {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci", "spin"},
};

/* What the standing upcalls answer with, and what they saw. configure()
 * resets every counter, so each test starts uncalled. */
static uint8_t g_goal_decision;
static uint8_t g_goal_calls;
static uint8_t g_goal_index;
static uint8_t g_goal_seq;
static uint16_t g_goal_len;
static uint8_t g_cancel_decision;
static uint8_t g_cancel_calls;
static uint8_t g_cancel_index;
static uint8_t g_cancel_seq;

void r2s_action_on_goal(uint8_t index, uint8_t goal_seq, const uint8_t *payload, uint16_t len)
{
  (void)payload;
  g_goal_calls++;
  g_goal_index = index;
  g_goal_seq = goal_seq;
  g_goal_len = len;
  (void)r2s_actions_answer_goal(index, goal_seq, g_goal_decision);
}

void r2s_action_on_cancel(uint8_t index, uint8_t goal_seq)
{
  g_cancel_calls++;
  g_cancel_index = index;
  g_cancel_seq = goal_seq;
  (void)r2s_actions_answer_cancel(index, goal_seq, g_cancel_decision);
}

static void configure(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
  g_goal_decision = R2S_ACT_ACCEPTED;
  g_goal_calls = 0u;
  g_goal_index = 0xFFu;
  g_goal_seq = 0xFFu;
  g_goal_len = 0xFFFFu;
  g_cancel_decision = R2S_ACT_CANCEL_ACCEPTED;
  g_cancel_calls = 0u;
  g_cancel_index = 0xFFu;
  g_cancel_seq = 0xFFu;
  r2s_init();
}

/* The three-action table for the slot tests: direct answers need no walk. */
static const r2s_action_t three_actions[] = {
  {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci",
    "spin0"},
  {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci",
    "spin1"},
  {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci",
    "spin2"},
};

static void configure_three(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(three_actions, 3));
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

/* Moves to CONNECTED the way the handshake does: READY with a nonzero
 * token, answered in ANNOUNCING. */
static void connect(void)
{
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
}

/* Answers the walk for the bound action, so later tests start resolved. */
static void resolve_walk(void)
{
  const uint8_t declare_answer[] = {0x03u, 0x00u, 0x00u, 0x00u};

  feed_host(8, 0, (const uint8_t[]) {0x01u, 0x00u}, 2);
  feed_host(8, 1, declare_answer, sizeof declare_answer);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_OK, r2s_actions_status(0));
}

/* covers: ACT-7 */
void test_actions_count_matches_configured_table(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(NULL, 0));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_count());
}

/* covers: ACT-7 */
void test_actions_get_copy_and_declare_len(void)
{
  const r2s_action_t *got;
  r2s_action_t out;
  uint8_t hash[8] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u};

  configure();
  got = r2s_actions_get(0u);
  if (got == NULL) {
    TEST_FAIL_MESSAGE("bound table entry missing");
    return;
  }
  TEST_ASSERT_EQUAL_STRING("test_msgs/action/Fibonacci", got->type_name);
  TEST_ASSERT_EQUAL_STRING("spin", got->action_name);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(hash, got->type_hash, 8u);
  TEST_ASSERT_NULL(r2s_actions_get(1u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_copy(0u, &out));
  TEST_ASSERT_EQUAL_STRING("spin", out.action_name);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_copy(1u, &out));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_copy(0u, NULL));
  /* Opcode, index, hash, the 26-byte type name and the 4-byte action name. */
  TEST_ASSERT_EQUAL_UINT16(1u + 1u + 8u + 1u + 26u + 1u + 4u, r2s_actions_declare_len(0u));
  TEST_ASSERT_EQUAL_UINT16(0u, r2s_actions_declare_len(1u));
}

/* covers: ACT-7 */
void test_actions_configure_refuses_a_table_it_cannot_announce(void)
{
  static r2s_action_t null_type[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, NULL, "spin"},
  };
  static r2s_action_t null_name[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci", NULL},
  };
  static char long_name[600];
  static r2s_action_t long_table[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci", ""},
  };
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_configure(NULL, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_configure(null_type, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_configure(null_name, 1));
  memset(long_name, 'n', sizeof long_name - 1u);
  long_name[sizeof long_name - 1u] = '\0';
  long_table[0].action_name = long_name;
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_configure(long_table, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_configure(one_action, (uint8_t)(R2S_ACTION_MAX_COUNT + 1u)));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_count());
}

/* covers: ACT-1, ACT-7 */
void test_actions_query_known_index_answers_declare(void)
{
  const uint8_t query[] = {0x01u, 0x00u};
  /* DECLARE index 0, the Fibonacci hash, type and action names. */
  const uint8_t declare[] = {0x02u, 0x00u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u,
    0x1au,
    't', 'e', 's', 't', '_', 'm', 's', 'g', 's', '/', 'a',
    'c', 't', 'i', 'o', 'n', '/', 'F', 'i', 'b', 'o', 'n',
    'a', 'c', 'c', 'i', 0x04u, 's', 'p', 'i', 'n'};

  configure();
  feed_host(8, 0, query, sizeof query);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 0, declare, sizeof declare);
}

/* covers: ACT-7 */
void test_actions_query_for_unknown_index_answers_status_1_plain(void)
{
  const uint8_t query[] = {0x01u, 0x09u};
  /* A plain reply under the request retry carries rel_seq 0. */
  const uint8_t status[] = {0x03u, 0x00u, 0x09u, 0x01u};

  configure();
  feed_host(8, 0, query, sizeof query);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 0, status, sizeof status);
}

/* covers: ACT-7 */
void test_actions_status_records_the_host_verdict(void)
{
  const uint8_t verdict[] = {0x03u, 0x00u, 0x00u, 0x00u};

  configure();
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(0));
  feed_host(8, 0, verdict, sizeof verdict);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_OK, r2s_actions_status(0));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(1));
}

/* covers: ACT-1, ACT-7, SYS-5 */
void test_actions_bad_walk_frames_are_refused(void)
{
  const uint8_t short_query[] = {0x01u};
  const uint8_t bad_status[] = {0x03u, 0x00u, 0x00u, 0x09u};
  const uint8_t status_past[] = {0x03u, 0x00u, 0x05u, 0x00u};

  configure();
  feed_host(8, 0, short_query, sizeof short_query);
  feed_host(8, 1, bad_status, sizeof bad_status);
  feed_host(8, 2, status_past, sizeof status_past);
  /* HELLO plus three refused frames: nothing else goes out. */
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(0));
}

/* covers: ACT-9, SES-3 */
void test_actions_goal_in_announcing_is_answered_with_hello(void)
{
  /* GOAL rel 0, goal 0, action 0, order 5. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};

  configure();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
}

/* covers: ACT-3, ACT-8 */
void test_actions_goal_accepted_answers_and_runs(void)
{
  /* GOAL rel 0, goal 0, action 0, order 5. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, ack, sizeof ack);
  assert_tx(1, 8, 1, accepted, sizeof accepted);
  TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_index);
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_seq);
  TEST_ASSERT_EQUAL_UINT16(4, g_goal_len);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_goal_seq(0));
}

/* covers: ACT-4, ACT-8 */
void test_actions_goal_rejected_leaves_idle(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t rejected[] = {0x05u, 0x00u, 0x00u, 0x01u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  g_goal_decision = R2S_ACT_REJECTED;
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 1, rejected, sizeof rejected);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
}

/* covers: ACT-4 */
void test_actions_goal_for_unknown_index_answers_unknown_action(void)
{
  /* GOAL rel 0, goal 0, action 5 past the table. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x05u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x00u};
  const uint8_t unknown[] = {0x05u, 0x00u, 0x00u, 0x03u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, ack, sizeof ack);
  assert_tx(1, 8, 1, unknown, sizeof unknown);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
}

/* A GOAL at exactly the count, with the spare slot left resolved by a
 * shrink: only the index arm can refuse it, so the answer stays
 * unknown-action and never busy.
 * covers: ACT-4 */
void test_actions_goal_at_the_count_answers_unknown_action(void)
{
  /* GOAL rel 0, goal 0, action 1 at the count. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x01u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t query[] = {0x01u, 0x01u};
  const uint8_t verdict[] = {0x03u, 0x00u, 0x01u, 0x00u};
  const uint8_t unknown[] = {0x05u, 0x00u, 0x00u, 0x03u};

  configure_three();
  resolve_walk();
  feed_host(8, 0, query, sizeof query);
  feed_host(8, 1, verdict, sizeof verdict);
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  /* The ack rides the session counter, which earlier tests advance, so only
   * the unknown-action answer carries an exact frame here. */
  assert_tx(1, 8, 2, unknown, sizeof unknown);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
}

/* covers: ACT-4, ACT-7 */
void test_actions_goal_with_unresolved_walk_answers_unknown_action(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t unknown[] = {0x05u, 0x00u, 0x00u, 0x03u};

  configure();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 0, unknown, sizeof unknown);
}

/* covers: ACT-4, ACT-8 */
void test_actions_second_goal_is_busy_and_leaves_the_active_goal(void)
{
  /* First goal 0, order 5; second goal 1, order 6, new rel seq. */
  const uint8_t first[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t second[] = {0x04u, 0x01u, 0x01u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t second_ack[] = {0x08u, 0x01u};
  const uint8_t busy[] = {0x05u, 0x01u, 0x01u, 0x02u};
  const uint8_t host_ack[] = {0x08u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, first, sizeof first);
  feed_host(6, 0, host_ack, sizeof host_ack);
  feed_host(8, 1, second, sizeof second);
  TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(2, 6, 1, second_ack, sizeof second_ack);
  assert_tx(3, 8, 2, busy, sizeof busy);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_goal_seq(0));
}

/* covers: REL-8 */
void test_actions_goal_after_a_giveup_applies(void)
{
  /* GOAL rel 0, goal 0, order 5; then GOAL rel 2, goal 1, order 6: rel 1
   * never arrived, so the sender gave it up. */
  const uint8_t first[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t next[] = {0x04u, 0x02u, 0x01u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t next_ack[] = {0x08u, 0x02u};
  const uint8_t busy[] = {0x05u, 0x01u, 0x01u, 0x02u};
  const uint8_t host_ack[] = {0x08u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, first, sizeof first);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  feed_host(6, 0, host_ack, sizeof host_ack);
  /* The skipped GOAL applies: acked on its own rel seq, and answered busy
   * without touching the active goal. */
  feed_host(8, 1, next, sizeof next);
  TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(2, 6, 1, next_ack, sizeof next_ack);
  assert_tx(3, 8, 2, busy, sizeof busy);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_goal_seq(0));
}

/* covers: REL-8 */
void test_actions_duplicate_goal_is_acked_not_applied(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t resend[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  feed_host(8, 1, resend, sizeof resend);
  TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(2, 6, 1, ack, sizeof ack);
}

/* covers: ACT-1, SYS-5 */
void test_actions_bad_goal_and_cancel_frames_are_refused(void)
{
  const uint8_t short_goal[] = {0x04u, 0x00u, 0x00u};
  const uint8_t bad_op[] = {0x0Au, 0x00u, 0x00u, 0x00u};
  const uint8_t short_cancel[] = {0x06u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, short_goal, sizeof short_goal);
  feed_host(8, 1, bad_op, sizeof bad_op);
  feed_host(8, 2, short_cancel, sizeof short_cancel);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_calls);
}

/* covers: ACT-7 */
void test_actions_query_in_connected_is_refused(void)
{
  const uint8_t query[] = {0x01u, 0x00u};

  configure();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, query, sizeof query);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* Starts goal 0, order 5, accepted, with the walk resolved. */
static void start_goal(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-5, ACT-8 */
void test_actions_cancel_accepted_moves_to_canceling(void)
{
  /* CANCEL rel 1, goal 0. */
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x01u};
  const uint8_t accepted[] = {0x07u, 0x01u, 0x00u, 0x00u};
  const uint8_t goal_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  fake_port_tx_clear();
  feed_host(8, 1, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT8(1, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_index);
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_seq);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 1, ack, sizeof ack);
  assert_tx(1, 8, 2, accepted, sizeof accepted);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_CANCELING, r2s_actions_state(0));
}

/* covers: ACT-5 */
void test_actions_cancel_for_unknown_goal_answers_unknown(void)
{
  /* CANCEL rel 0, goal 7 with no active goal. */
  const uint8_t cancel[] = {0x06u, 0x00u, 0x07u};
  const uint8_t unknown[] = {0x07u, 0x00u, 0x07u, 0x02u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 1, unknown, sizeof unknown);
}

/* covers: ACT-5, ACT-8 */
void test_actions_cancel_rejected_stays_executing(void)
{
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t rejected[] = {0x07u, 0x01u, 0x00u, 0x01u};
  const uint8_t goal_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  fake_port_tx_clear();
  g_cancel_decision = R2S_ACT_CANCEL_REJECTED;
  feed_host(8, 1, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 2, rejected, sizeof rejected);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-5 */
void test_actions_duplicate_cancel_is_acked_not_applied(void)
{
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x01u};
  const uint8_t goal_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  fake_port_tx_clear();
  feed_host(8, 1, cancel, sizeof cancel);
  feed_host(8, 2, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT8(1, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(2, 6, 2, ack, sizeof ack);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_CANCELING, r2s_actions_state(0));
}

/* covers: ACT-3, ACT-8 */
void test_actions_feedback_sends_best_effort_while_executing(void)
{
  /* Partial sequence [0, 1, 2] as packed Feedback bytes. */
  const uint8_t feedback[] = {0x00u, 0x00u, 0x00u, 0x00u, 0x01u, 0x00u,
    0x00u, 0x00u, 0x02u, 0x00u, 0x00u, 0x00u};
  const uint8_t want[] = {0x08u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x01u,
    0x00u, 0x00u, 0x00u, 0x02u, 0x00u, 0x00u, 0x00u};
  const uint8_t host_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, host_ack, sizeof host_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_feedback(0u, 0u, feedback, sizeof feedback));
  /* Best effort: one frame, no rel_seq, no ack chatter. */
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, want, sizeof want);
}

/* covers: ACT-8 */
void test_actions_feedback_while_idle_sends_nothing(void)
{
  const uint8_t feedback[] = {0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(0u, 0u, feedback, sizeof feedback));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(0u, 7u, feedback, sizeof feedback));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(5u, 0u, feedback, sizeof feedback));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-9 */
void test_actions_feedback_while_announcing_fails_not_connected(void)
{
  const uint8_t feedback[] = {0x00u};
  /* code 5, actions channel, one occurrence, no field. */
  const uint8_t report[] = {0x05u, 0x08u, 0x01u, 0x00u, 0xFFu};

  configure();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED,
    r2s_actions_feedback(0u, 0u, feedback, sizeof feedback));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 5, 0, report, sizeof report);
}

/* covers: ACT-3, ACT-6, ACT-8 */
void test_actions_result_succeeds_and_returns_to_idle(void)
{
  /* Sequence [0, 1, 2, 3] as packed Result bytes, succeeded. */
  const uint8_t result[] = {0x00u, 0x00u, 0x00u, 0x00u, 0x01u, 0x00u, 0x00u, 0x00u,
    0x02u, 0x00u, 0x00u, 0x00u, 0x03u, 0x00u, 0x00u, 0x00u};
  const uint8_t want[] = {0x09u, 0x01u, 0x00u, 0x04u, 0x00u, 0x00u, 0x00u, 0x00u, 0x01u, 0x00u,
    0x00u, 0x00u, 0x02u, 0x00u, 0x00u, 0x00u, 0x03u, 0x00u, 0x00u, 0x00u};
  const uint8_t host_ack[] = {0x08u, 0x00u};
  const uint8_t result_ack[] = {0x08u, 0x01u};

  start_goal();
  feed_host(6, 0, host_ack, sizeof host_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, want, sizeof want);
  feed_host(6, 1, result_ack, sizeof result_ack);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-8 */
void test_actions_result_keeps_the_goal_busy_until_acked(void)
{
  const uint8_t result[] = {0x00u};
  /* GOAL rel 1, goal 1, order 6. */
  const uint8_t goal[] = {0x04u, 0x01u, 0x01u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t host_ack[] = {0x08u, 0x00u};
  const uint8_t result_ack[] = {0x08u, 0x01u};
  const uint8_t want_result[] = {0x09u, 0x01u, 0x00u, 0x04u, 0x00u};
  const uint8_t want_ack[] = {0x08u, 0x01u};
  /* GOAL_RESP rel 2, goal 1, busy. */
  const uint8_t want_busy[] = {0x05u, 0x02u, 0x01u, 0x02u};

  start_goal();
  feed_host(6, 0, host_ack, sizeof host_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  /* The RESULT is on the wire but unacked: the goal stays busy, so the
   * next GOAL never reaches the layer and is refused instead. */
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  feed_host(8, 1, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  /* The ack retires the RESULT and the goal, and the busy answer goes out. */
  feed_host(6, 1, result_ack, sizeof result_ack);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, want_result, sizeof want_result);
  assert_tx(1, 6, 1, want_ack, sizeof want_ack);
  assert_tx(2, 8, 3, want_busy, sizeof want_busy);
}

/* covers: ACT-8 */
void test_actions_second_result_for_the_same_goal_is_refused(void)
{
  const uint8_t result[] = {0x00u};
  const uint8_t host_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, host_ack, sizeof host_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  /* One terminal verdict per goal: the second decides nothing. */
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-8 */
void test_actions_feedback_past_the_terminal_result_is_refused(void)
{
  const uint8_t result[] = {0x00u};
  const uint8_t feedback[] = {0x00u};
  const uint8_t host_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, host_ack, sizeof host_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  /* Feedback past the terminal RESULT reports on a goal that is over. */
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
    r2s_actions_feedback(0u, 0u, feedback, sizeof feedback));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-8 */
void test_actions_flight_check_matches_only_its_own_goal(void)
{
  const uint8_t result[] = {0x00u};

  configure_three();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 1u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  r2s_actions_on_ack(0u, r2s_port_tick());
  r2s_actions_on_ack(1u, r2s_port_tick());
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  /* The outstanding RESULT belongs to goal 0, so goal 1 still answers. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_answer_cancel(1u, 1u, R2S_ACT_CANCEL_REJECTED));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(1));
}

/* covers: ACT-8 */
void test_actions_flight_check_matches_only_its_own_pending_goal(void)
{
  const uint8_t result[] = {0x00u};

  configure_three();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 1u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  r2s_actions_on_ack(0u, r2s_port_tick());
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  /* The pending RESULT belongs to goal 0, so goal 1 still answers past
   * the full slots with TX_BUSY rather than a bounds refusal. */
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY,
    r2s_actions_answer_cancel(1u, 1u, R2S_ACT_CANCEL_REJECTED));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(1));
}

/* covers: ACT-8 */
void test_actions_cancel_past_a_pending_result_is_refused(void)
{
  const uint8_t accepted[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t result[] = {0x00u};

  configure();
  resolve_walk();
  connect();
  feed_host(8, 0, accepted, sizeof accepted);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  /* The GOAL_RESP is still outstanding, so the RESULT waits behind it,
   * and the goal with it: a cancel past that decides nothing. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
    r2s_actions_answer_cancel(0u, 0u, R2S_ACT_CANCEL_REJECTED));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-8, REL-2 */
void test_actions_dropped_result_for_a_gone_goal_retires_nothing(void)
{
  const uint8_t result[] = {0x00u};
  const uint8_t empty[1] = {0u};
  const uint8_t host_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, host_ack, sizeof host_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  /* A fresh table drops the goal the RESULT belongs to: the drop still
   * counts, but there is nothing left to retire. Rebinding alone keeps
   * the retry stream, so the giveup still runs against the gone goal. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  for (uint8_t retry = 0u; retry < 4u; retry++) {
    fake_port_advance(500);
    feed_host(4, retry, empty, 0);
  }
  TEST_ASSERT_EQUAL_UINT16(1, r2s_framer_counters()->dropped_frames);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
}

/* covers: ACT-8, REL-2 */
void test_actions_result_giveup_returns_the_goal_to_idle(void)
{
  const uint8_t result[] = {0x00u};
  const uint8_t empty[1] = {0u};
  /* GOAL rel 1, goal 1, order 6. */
  const uint8_t goal[] = {0x04u, 0x01u, 0x01u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t host_ack[] = {0x08u, 0x00u};

  start_goal();
  feed_host(6, 0, host_ack, sizeof host_ack);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  for (uint8_t retry = 0u; retry < 4u; retry++) {
    fake_port_advance(500);
    feed_host(4, retry, empty, 0);
  }
  /* Three retries, then the drop: the goal is over either way. */
  TEST_ASSERT_EQUAL_UINT16(1, r2s_framer_counters()->dropped_frames);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  feed_host(8, 1, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(2, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-6, ACT-8 */
void test_actions_canceled_result_after_accepted_cancel(void)
{
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t host_ack_cancel[] = {0x08u, 0x01u};
  const uint8_t canceled[] = {0x09u, 0x02u, 0x00u, 0x05u};

  start_goal();
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  feed_host(8, 1, cancel, sizeof cancel);
  feed_host(6, 1, host_ack_cancel, sizeof host_ack_cancel);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_result(0u, 0u, R2S_ACT_CANCELED, NULL, 0));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_CANCELING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 3, canceled, sizeof canceled);
  {
    const uint8_t result_ack[] = {0x08u, 0x02u};

    feed_host(6, 2, result_ack, sizeof result_ack);
    TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  }
}

/* covers: ACT-8 */
void test_actions_result_without_active_goal_sends_nothing(void)
{
  const uint8_t result[] = {0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_result(0u, 7u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_result(5u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-6 */
void test_actions_result_with_bad_outcome_sends_nothing(void)
{
  const uint8_t result[] = {0x00u};

  start_goal();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_result(0u, 0u, 3u, result, sizeof result));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_result(0u, 0u, 7u, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-4, ACT-5 */
void test_actions_answers_refuse_bad_decisions(void)
{
  start_goal();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_answer_goal(0u, 0u, 4u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_answer_cancel(0u, 0u, 3u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_answer_goal(5u, 0u, R2S_ACT_REJECTED));
}

/* covers: REL-2, REL-4 */
void test_actions_goal_resp_retransmits_then_gives_up_counted(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t empty[1] = {0u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  /* Three retries, each with the next frame seq and the same rel seq. The
   * walk fed two frames past the params test's one, so the heartbeat
   * counts start at four received. */
  for (uint16_t retry = 1u; retry <= 3u; retry++) {
    uint8_t want[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};

    fake_port_advance(500);
    feed_host(4, (uint8_t)(retry - 1u), empty, 0);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(2u + 2u * retry), fake_port_tx_frame_count());
    assert_tx((uint16_t)(2u * retry), 8, (uint8_t)(retry + 1u), accepted, sizeof accepted);
    want[0] = (uint8_t)(retry + 3u);
    assert_tx((uint16_t)(2u * retry + 1u), 4, (uint8_t)(retry - 1u), want, sizeof want);
  }
  /* Spent: no fourth response, and the drop counted with the heartbeat. */
  {
    uint8_t want[8] = {7u, 0u, 0u, 0u, 0u, 0u, 1u, 0u};

    fake_port_advance(500);
    feed_host(4, 3, empty, 0);
    TEST_ASSERT_EQUAL_UINT16(9, fake_port_tx_frame_count());
    assert_tx(8, 4, 3, want, sizeof want);
  }
}

/* covers: REL-1, REL-2 */
void test_actions_host_ack_stops_the_retry(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x00u};
  const uint8_t empty[1] = {0u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  feed_host(6, 0, ack, sizeof ack);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  for (uint8_t step = 0u; step < 4u; step++) {
    fake_port_advance(500);
    feed_host(4, step, empty, 0);
  }
  TEST_ASSERT_EQUAL_UINT16(6, fake_port_tx_frame_count());
}

/* covers: REL-2, REL-8, REL-9, ACT-8 */
void test_actions_full_slots_report_busy_without_answering(void)
{
  /* GOAL rel 0, goal 0, order 5; RESULT rel 1, succeeded. */
  const uint8_t first[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t result[] = {0x00u};
  /* GOAL rel 1, goal 1, order 6. */
  const uint8_t second[] = {0x04u, 0x01u, 0x01u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t ack_second[] = {0x08u, 0x01u};
  /* A TX_BUSY report names the actions channel and the dropped goal. */
  const uint8_t busy[] = {0x06u, 0x08u, 0x01u, 0x00u, 0x00u};
  const uint8_t heartbeat[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, first, sizeof first);
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  /* A second past the busy window: a GOAL with both response slots full
   * is acked, reported busy and dropped instead of answered, so the
   * bridge call timeout answers it. */
  fake_port_advance(1000);
  fake_port_tx_clear();
  {
    const uint8_t retried[] = {0x05u, 0x00u, 0x00u, 0x00u};

    feed_host(8, 1, second, sizeof second);
    TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
    TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
    assert_tx(0, 8, 2, retried, sizeof retried);
    assert_tx(1, 4, 0, heartbeat, sizeof heartbeat);
    assert_tx(2, 6, 1, ack_second, sizeof ack_second);
    assert_tx(3, 5, 0, busy, sizeof busy);
    /* The dropped frame is counted, and the goal never runs. */
    TEST_ASSERT_EQUAL_UINT16(1, r2s_framer_counters()->dropped_frames);
    TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  }
}

/* covers: ACT-8 */
void test_actions_feedback_and_result_refuse_a_foreign_goal_seq(void)
{
  const uint8_t feedback[] = {0x00u};
  const uint8_t result[] = {0x00u};

  start_goal();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(0u, 7u, feedback, sizeof feedback));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_result(0u, 7u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-4, ACT-5 */
void test_actions_answers_refuse_a_goal_the_state_no_longer_holds(void)
{
  const uint8_t result[] = {0x00u};

  start_goal();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
    r2s_actions_answer_cancel(0u, 7u, R2S_ACT_CANCEL_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_actions_goal_seq(0));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
    r2s_actions_answer_cancel(0u, 0u, R2S_ACT_CANCEL_ACCEPTED));
}

/* covers: SES-3 */
void test_actions_empty_frame_in_announcing_is_answered_with_hello(void)
{
  const uint8_t empty[1] = {0u};

  configure();
  fake_port_tx_clear();
  feed_host(8, 0, empty, 0);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-7 */
void test_actions_ram_table_copies_from_ram(void)
{
  static r2s_action_t ram_table[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci",
      "spin"},
  };
  r2s_action_t out;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure_ram(ram_table, 1));
  TEST_ASSERT_EQUAL_UINT8(1, r2s_actions_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_copy(0u, &out));
  TEST_ASSERT_EQUAL_STRING("test_msgs/action/Fibonacci", out.type_name);
  TEST_ASSERT_EQUAL_STRING("spin", out.action_name);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0u));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(1u));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(0u));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_goal_seq(0u));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_goal_seq(1u));
}

/* covers: ACT-7 */
void test_actions_configure_refuses_a_name_past_the_varint_limit(void)
{
  static char huge[R2S_VARINT_MAX + 2u];
  static r2s_action_t huge_table[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci",
      huge},
  };

  memset(huge, 'n', sizeof huge - 1u);
  huge[sizeof huge - 1u] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_configure(huge_table, 1));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_count());
}

/* covers: ACT-7 */
void test_actions_configure_refuses_a_type_past_the_varint_limit(void)
{
  static char huge[R2S_VARINT_MAX + 2u];
  static r2s_action_t huge_table[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, huge, "spin"},
  };

  memset(huge, 't', sizeof huge - 1u);
  huge[sizeof huge - 1u] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_configure(huge_table, 1));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_count());
}

/* covers: ACT-9 */
void test_actions_answer_goal_refuses_when_not_connected(void)
{
  configure();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED,
                           r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
}

/* covers: ACT-4, REL-2 */
void test_actions_answer_goal_reports_busy_slots(void)
{
  configure_three();
  connect();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 1u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY, r2s_actions_answer_goal(2u, 2u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(2u));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_goal_seq(2u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-9 */
void test_actions_answer_cancel_refuses_when_not_connected(void)
{
  configure();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED,
                           r2s_actions_answer_cancel(0u, 0u, R2S_ACT_CANCEL_ACCEPTED));
}

/* covers: ACT-8, REL-2 */
void test_actions_answer_cancel_reports_busy_slots(void)
{
  configure_three();
  connect();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_answer_cancel((uint8_t)(R2S_ACTION_MAX_COUNT + 1u),
                                                       0u,
                                                       R2S_ACT_CANCEL_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_answer_cancel(2u, 0u, R2S_ACT_CANCEL_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_answer_cancel(0u, 7u, R2S_ACT_CANCEL_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 1u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY,
                           r2s_actions_answer_cancel(0u, 0u, R2S_ACT_CANCEL_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-5, REL-2 */
void test_actions_result_reports_busy_slots(void)
{
  configure_three();
  connect();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 1u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY,
                           r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, NULL, 0u));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-5 */
void test_actions_feedback_rejects_a_null_body(void)
{
  const uint8_t empty_feedback[] = {0x08u, 0x00u, 0x00u};

  start_goal();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(0u, 0u, NULL, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(9u, 0u, NULL, 0u));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0u));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  /* A null body with no bytes is an empty feedback. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_feedback(0u, 0u, NULL, 0u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, empty_feedback, sizeof empty_feedback);
}

/* covers: ACT-5 */
void test_actions_feedback_rejects_an_oversize_body(void)
{
  static uint8_t big[R2S_MAX_FRAME];
  const uint8_t one[] = {0x00u};

  start_goal();
  fake_port_tx_clear();
  memset(big, 0x11, sizeof big);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(0u, 0u, big, sizeof big));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_feedback(0u, 0u, one, sizeof one));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-5, REL-6 */
void test_actions_feedback_fails_cleanly_without_tx_space(void)
{
  const uint8_t one[] = {0x00u};

  start_goal();
  fake_port_tx_clear();
  fake_port_set_tx_free(0u);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_TX_BUSY, r2s_actions_feedback(0u, 0u, one, sizeof one));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-5 */
void test_actions_feedback_refuses_without_a_goal(void)
{
  const uint8_t one[] = {0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(0u, 0u, one, sizeof one));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-8 */
void test_actions_second_cancel_while_canceling_stays_canceling(void)
{
  /* CANCEL rel 1, goal 0, then CANCEL rel 2, goal 0. */
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t again[] = {0x06u, 0x02u, 0x00u};
  const uint8_t goal_ack[] = {0x08u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x02u};

  start_goal();
  feed_host(6, 0, goal_ack, sizeof goal_ack);
  fake_port_tx_clear();
  feed_host(8, 1, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_CANCELING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(1, g_cancel_calls);
  fake_port_tx_clear();
  feed_host(8, 2, again, sizeof again);
  TEST_ASSERT_EQUAL_UINT8(2, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_CANCELING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 6, 2, ack, sizeof ack);
}

/* covers: ACT-5 */
void test_actions_result_rejects_a_null_body(void)
{
  start_goal();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, NULL, 1u));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0u));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-5 */
void test_actions_result_reports_canceled_and_aborted(void)
{
  const uint8_t one[] = {0x00u};
  const uint8_t ack_goal[] = {0x08u, 0x00u};
  const uint8_t canceled[] = {0x09u, 0x01u, 0x00u, 0x05u, 0x00u};
  const uint8_t aborted[] = {0x09u, 0x01u, 0x00u, 0x06u, 0x00u};

  start_goal();
  feed_host(6, 0, ack_goal, sizeof ack_goal);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_result(0u, 0u, R2S_ACT_CANCELED, one, sizeof one));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, canceled, sizeof canceled);
  start_goal();
  feed_host(6, 0, ack_goal, sizeof ack_goal);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_result(0u, 0u, R2S_ACT_ABORTED, one, sizeof one));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, aborted, sizeof aborted);
}

/* covers: ACT-5 */
void test_actions_result_rejects_an_oversize_body(void)
{
  static uint8_t big[R2S_MAX_FRAME];
  const uint8_t one[] = {0x00u};

  start_goal();
  fake_port_tx_clear();
  memset(big, 0x11, sizeof big);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, big, sizeof big));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, one, sizeof one));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0u));
}

/* covers: ACT-7, REL-6 */
void test_actions_declare_sends_nothing_without_tx_space(void)
{
  configure();
  fake_port_tx_clear();
  fake_port_set_tx_free(0u);
  feed_host(8, 0, (const uint8_t[]) {0x01u, 0x00u}, 2);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-7, REL-6 */
void test_actions_status_sends_nothing_without_tx_space(void)
{
  configure();
  fake_port_tx_clear();
  fake_port_set_tx_free(0u);
  feed_host(8, 0, (const uint8_t[]) {0x01u, 0x05u}, 2);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-8, SYS-5 */
void test_actions_cancel_with_a_long_frame_is_refused(void)
{
  const uint8_t long_cancel[] = {0x06u, 0x01u, 0x00u, 0xFFu};
  uint16_t refused_before;

  start_goal();
  refused_before = r2s_framer_counters()->dropped_frames;
  fake_port_tx_clear();
  feed_host(8, 1, long_cancel, sizeof long_cancel);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(refused_before + 1u),
                           r2s_framer_counters()->dropped_frames);
}

/* covers: REL-2, REL-8, REL-9, ACT-8 */
void test_actions_full_slots_report_busy_without_answering_cancel(void)
{
  /* GOAL rel 0, goal 0, order 5. CANCEL rel 1, goal 0. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t cancel[] = {0x06u, 0x01u, 0x00u};
  const uint8_t ack_cancel[] = {0x08u, 0x01u};
  const uint8_t retried[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t heartbeat[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
  /* A TX_BUSY report names the actions channel without an action. */
  const uint8_t busy[] = {0x06u, 0x08u, 0x01u, 0x00u, 0xFFu};

  configure_three();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 5u, R2S_ACT_ACCEPTED));
  /* A second past the busy window: a CANCEL with both response slots
   * full is acked, reported busy and dropped instead of answered, so the
   * bridge call timeout answers it. */
  fake_port_advance(1000);
  fake_port_tx_clear();
  feed_host(8, 1, cancel, sizeof cancel);
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, retried, sizeof retried);
  assert_tx(1, 4, 0, heartbeat, sizeof heartbeat);
  assert_tx(2, 6, 1, ack_cancel, sizeof ack_cancel);
  assert_tx(3, 5, 0, busy, sizeof busy);
  /* The dropped frame is counted, and the goal keeps executing. */
  TEST_ASSERT_EQUAL_UINT16(1, r2s_framer_counters()->dropped_frames);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: ACT-8 */
/* A goal left past the table by a shrink: the accessors must still report
 * the past-the-end defaults, not the leftover slot.
 * covers: ACT-1 */
void test_actions_accessors_report_defaults_past_a_shrink(void)
{
  const uint8_t query[] = {0x01u, 0x01u};
  const uint8_t verdict[] = {0x03u, 0x00u, 0x01u, 0x00u};

  configure_three();
  resolve_walk();
  feed_host(8, 0, query, sizeof query);
  feed_host(8, 1, verdict, sizeof verdict);
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 7u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(1));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_actions_goal_seq(1));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(1));
}

/* A goal left past the table by a shrink: the cancel walk must not find it.
 * covers: ACT-2 */
void test_actions_cancel_ignores_a_goal_past_the_table(void)
{
  const uint8_t ack_goal[] = {0x08u, 0x00u};
  const uint8_t stranger[] = {0x06u, 0x01u, 0x07u};
  const uint8_t unknown[] = {0x07u, 0x01u, 0x07u, 0x02u};

  configure_three();
  resolve_walk();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 7u, R2S_ACT_ACCEPTED));
  feed_host(6, 0, ack_goal, sizeof ack_goal);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  g_cancel_decision = R2S_ACT_CANCEL_ACCEPTED;
  g_cancel_calls = 0u;
  fake_port_tx_clear();
  feed_host(8, 1, stranger, sizeof stranger);
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  /* The ack rides the session counter, which earlier tests advance, so only
   * the unknown-goal answer carries an exact frame here. */
  assert_tx(1, 8, 2, unknown, sizeof unknown);
}

void test_actions_cancel_for_an_unknown_goal_seq_answers_unknown(void)
{
  const uint8_t stranger[] = {0x06u, 0x01u, 0x07u};
  const uint8_t ack_goal[] = {0x08u, 0x00u};
  const uint8_t ack[] = {0x08u, 0x01u};
  const uint8_t unknown[] = {0x07u, 0x01u, 0x07u, 0x02u};

  start_goal();
  feed_host(6, 0, ack_goal, sizeof ack_goal);
  fake_port_tx_clear();
  feed_host(8, 1, stranger, sizeof stranger);
  TEST_ASSERT_EQUAL_UINT8(0, g_cancel_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6, 1, ack, sizeof ack);
  assert_tx(1, 8, 2, unknown, sizeof unknown);
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
}

/* covers: REL-2 */
void test_actions_ack_without_a_match_is_ignored(void)
{
  const uint8_t empty[1] = {0u};
  const uint8_t ack[] = {0x08u, 0x00u};
  const uint8_t stray[] = {0x08u, 0x09u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(6, 0, ack, sizeof ack);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  start_goal();
  fake_port_tx_clear();
  feed_host(6, 0, stray, sizeof stray);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  /* The stray ack cleared nothing: the retry still goes out on time, next
   * to the periodic heartbeat. */
  fake_port_advance(500);
  feed_host(4, 0, empty, 0);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 8, 2, accepted, sizeof accepted);
}

/* covers: ACT-7, ACT-8, SYS-5 */
void test_actions_direct_frames_refuse_defensive_arms(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t not_query[] = {0x09u, 0x00u};
  const uint8_t long_query[] = {0x01u, 0x00u, 0x00u, 0x00u};
  const uint8_t bad_rel_status[] = {0x03u, 0x01u, 0x00u, 0x00u};

  configure();
  fake_port_tx_clear();
  r2s_actions_on_frame((const uint8_t[]) {0x00u}, 0u, 0u, 0u);
  r2s_actions_on_frame(goal, sizeof goal, 0u, 0u);
  r2s_actions_on_frame(not_query, sizeof not_query, 0u, 0u);
  r2s_actions_on_frame(long_query, sizeof long_query, 0u, 0u);
  r2s_actions_on_frame(bad_rel_status, sizeof bad_rel_status, 0u, 0u);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_calls);
}

/* covers: REL-1, REL-2 */
void test_actions_blocked_link_holds_the_response_for_retry(void)
{
  /* GOAL rel 0, goal 0, action 0, order 5. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  fake_port_set_tx_free(0u);
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  /* With space back the timer resends the response it never carried. */
  fake_port_set_tx_free(0xFFFFu);
  r2s_actions_poll(500u);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 8, 1, accepted, sizeof accepted);
}

/* covers: REL-2 */
void test_actions_busy_port_spends_no_retries(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t empty[1] = {0u};
  uint16_t dropped_before;

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  dropped_before = r2s_framer_counters()->dropped_frames;
  fake_port_set_tx_free(0u);
  for (uint8_t spin = 0u; spin < 5u; spin++) {
    fake_port_advance(500);
    feed_host(4, spin, empty, 0);
  }
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_take_overruns());
  TEST_ASSERT_EQUAL_UINT16(dropped_before, r2s_framer_counters()->dropped_frames);
  fake_port_set_tx_free(0xFFFFu);
  for (uint16_t retry = 1u; retry <= 3u; retry++) {
    fake_port_advance(500);
    feed_host(4, (uint8_t)(5u + retry - 1u), empty, 0);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(2u + 2u * retry), fake_port_tx_frame_count());
    assert_tx((uint16_t)(2u * retry), 8, (uint8_t)(retry + 1u), accepted, sizeof accepted);
  }
  TEST_ASSERT_EQUAL_UINT16(dropped_before, r2s_framer_counters()->dropped_frames);
  fake_port_advance(500);
  feed_host(4, 8, empty, 0);
  TEST_ASSERT_EQUAL_UINT16(9, fake_port_tx_frame_count());
  TEST_ASSERT_EQUAL_UINT16((uint16_t)(dropped_before + 1u), r2s_framer_counters()->dropped_frames);
}

/* covers: ACT-9, REL-5 */
void test_actions_reset_returns_to_idle_with_fresh_seqs(void)
{
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t result[] = {0x00u};

  start_goal();
  /* The link timeout re-announces: states, statuses and streams restart. */
  fake_port_advance(2500);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(0));
  /* No RESULT ever answers the pre-reset goal. */
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED,
                           r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, result, sizeof result));
  /* The new handshake restarts the rel seq at 0. */
  {
    const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};

    resolve_walk();
    connect();
    fake_port_tx_clear();
    feed_host(8, 0, goal, sizeof goal);
    TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
    assert_tx(1, 8, 1, accepted, sizeof accepted);
  }
}

/* covers: ACT-7 */
void test_actions_full_table_binds(void)
{
  static const r2s_action_t full[R2S_ACTION_MAX_COUNT] = {
    {{0u}, "t", "a0"},
    {{0u}, "t", "a1"},
    {{0u}, "t", "a2"},
    {{0u}, "t", "a3"},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(full, R2S_ACTION_MAX_COUNT));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACTION_MAX_COUNT, r2s_actions_count());
}

/* covers: ACT-7 */
void test_actions_table_at_the_frame_limit_binds(void)
{
  static char type[251];
  static char name[245];
  static const r2s_action_t fit[] = {
    {{0u}, type, name},
  };

  /* 10 fixed bytes, two two-byte varints, 250 and 244 name bytes: 508. */
  memset(type, 'a', 250);
  type[250] = '\0';
  memset(name, 'b', 244);
  name[244] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(fit, 1));
  TEST_ASSERT_EQUAL_UINT16(508, r2s_actions_declare_len(0));
}

/* covers: ACT-7 */
void test_actions_full_table_keeps_first_status_unknown(void)
{
  static const r2s_action_t full[R2S_ACTION_MAX_COUNT] = {
    {{0u}, "t", "a0"},
    {{0u}, "t", "a1"},
    {{0u}, "t", "a2"},
    {{0u}, "t", "a3"},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(full, R2S_ACTION_MAX_COUNT));
  r2s_init();
  /* The init loop covers every slot; a start past zero would leave one set. */
  for (uint8_t i = 0u; i < R2S_ACTION_MAX_COUNT; i++) {
    TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(i));
  }
}

/* covers: ACT-5 */
void test_actions_feedback_at_the_frame_limit_goes_out(void)
{
  static uint8_t big[505];

  memset(big, 0x5Au, sizeof big);
  configure();
  resolve_walk();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  fake_port_tx_clear();
  /* 3 header bytes and 505 Feedback bytes: exactly 508 on the wire. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_feedback(0u, 0u, big, sizeof big));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-4 */
void test_actions_answer_goal_accepts_the_unknown_action(void)
{
  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  /* The boundary decision still answers instead of refusing. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
                           r2s_actions_answer_goal(0u, 0u, R2S_ACT_UNKNOWN_ACTION));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* covers: ACT-4 */
void test_actions_answer_goal_past_the_table_is_refused(void)
{
  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_answer_goal(1u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-8 */
void test_actions_answer_cancel_accepts_the_unknown_goal(void)
{
  configure();
  resolve_walk();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  /* The ack frees the goal answer, so the cancel answer goes out at once. */
  feed_host(6, 0, (const uint8_t[]) {0x08u, 0x00u}, 2);
  fake_port_tx_clear();
  /* The boundary decision still answers instead of refusing. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK,
                           r2s_actions_answer_cancel(0u, 0u, R2S_ACT_CANCEL_UNKNOWN_GOAL));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
}

/* A live goal on slot 1, then a reconfigure that drops the table to one
 * action: the spare slot still holds its goal, so only the index arm can
 * refuse it. */
/* covers: ACT-4 */
void test_actions_answer_cancel_past_the_table_is_refused(void)
{
  configure_three();
  resolve_walk();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 7u, R2S_ACT_ACCEPTED));
  feed_host(6, 0, (const uint8_t[]) {0x08u, 0x00u}, 2);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_answer_cancel(1u, 7u, R2S_ACT_CANCEL_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-5 */
void test_actions_feedback_past_the_table_is_refused(void)
{
  static const uint8_t body[] = {0x5Au};

  configure_three();
  resolve_walk();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 7u, R2S_ACT_ACCEPTED));
  feed_host(6, 0, (const uint8_t[]) {0x08u, 0x00u}, 2);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_actions_feedback(1u, 7u, body, sizeof body));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ACT-6 */
void test_actions_result_past_the_table_is_refused(void)
{
  static const uint8_t body[] = {0x5Au};

  configure_three();
  resolve_walk();
  connect();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(1u, 7u, R2S_ACT_ACCEPTED));
  feed_host(6, 0, (const uint8_t[]) {0x08u, 0x00u}, 2);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_configure(one_action, 1));
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS,
                           r2s_actions_result(1u, 7u, R2S_ACT_SUCCEEDED, body, sizeof body));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: ERR-2, ACT-4 */
void test_actions_goal_notes_not_connected(void)
{
  /* code 5, actions channel, one occurrence, no field. */
  const uint8_t report[] = {0x05u, 0x08u, 0x01u, 0x00u, 0xFFu};

  configure();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED,
                           r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 5, 0, report, sizeof report);
}

/* covers: ERR-2, ACT-8 */
void test_actions_cancel_notes_not_connected(void)
{
  /* code 5, actions channel, one occurrence, no field. */
  const uint8_t report[] = {0x05u, 0x08u, 0x01u, 0x00u, 0xFFu};

  configure();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED,
                           r2s_actions_answer_cancel(0u, 0u, R2S_ACT_CANCEL_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 5, 0, report, sizeof report);
}

/* covers: ERR-2, ACT-5 */
void test_actions_result_notes_not_connected(void)
{
  /* code 5, actions channel, one occurrence, no field. */
  const uint8_t report[] = {0x05u, 0x08u, 0x01u, 0x00u, 0xFFu};

  configure();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED,
                           r2s_actions_result(0u, 0u, R2S_ACT_SUCCEEDED, NULL, 0u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 5, 0, report, sizeof report);
}

/* covers: ACT-7 */
void test_actions_walk_answers_query_and_status_at_the_count(void)
{
  /* QUERY index 1 past the one announced action, then a STATUS verdict
   * of 3 on the announced one. */
  const uint8_t query[] = {0x01u, 0x01u};
  const uint8_t plain[] = {0x03u, 0x00u, 0x01u, 0x01u};
  const uint8_t verdict[] = {0x03u, 0x00u, 0x00u, 0x03u};
  const r2s_framer_counters_t *count;

  configure();
  feed_host(8, 0, query, sizeof query);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 0, plain, sizeof plain);
  feed_host(8, 1, verdict, sizeof verdict);
  /* A verdict of 3 still stores: nothing is refused. */
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_NAME_CONFLICT, r2s_actions_status(0));
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(0, count->dropped_frames);
}

/* covers: ACT-7 */
void test_actions_walk_refuses_a_status_past_the_count(void)
{
  /* STATUS index 1 past the one announced action. */
  const uint8_t verdict[] = {0x03u, 0x00u, 0x01u, 0x01u};
  const r2s_framer_counters_t *count;

  configure();
  feed_host(8, 0, verdict, sizeof verdict);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(1, count->dropped_frames);
}

/* covers: ACT-7 */
void test_actions_walk_refuses_a_short_frame(void)
{
  const uint8_t short_frame[] = {0x01u};
  const r2s_framer_counters_t *count;

  configure();
  feed_host(8, 0, short_frame, sizeof short_frame);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(1, count->dropped_frames);
}

/* covers: ACT-4, ACT-8 */
void test_actions_exchange_refuses_short_frames(void)
{
  const uint8_t short_exchange[] = {0x04u, 0x00u};
  const uint8_t short_goal[] = {0x04u, 0x00u, 0x00u};
  const uint8_t short_cancel[] = {0x06u, 0x00u};
  const uint8_t unknown[] = {0x09u, 0x00u, 0x00u};
  const uint8_t empty[1] = {0u};
  const r2s_framer_counters_t *count;

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  /* A short frame, a short GOAL, a short CANCEL, an unknown opcode and an
   * empty frame: every one refused, none answered. */
  feed_host(8, 0, short_exchange, sizeof short_exchange);
  feed_host(8, 1, short_goal, sizeof short_goal);
  feed_host(8, 2, short_cancel, sizeof short_cancel);
  feed_host(8, 3, unknown, sizeof unknown);
  feed_host(8, 4, empty, 0);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(5, count->dropped_frames);
}

/* covers: ACT-4 */
void test_actions_minimal_goal_reaches_the_layer(void)
{
  /* GOAL rel 0, goal 0, index 0 with no body: the shortest valid goal. */
  const uint8_t goal[] = {0x04u, 0x00u, 0x00u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, goal, sizeof goal);
  TEST_ASSERT_EQUAL_UINT8(1, g_goal_calls);
  TEST_ASSERT_EQUAL_UINT8(0, g_goal_index);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 8, 1, accepted, sizeof accepted);
}

/* covers: REL-2 */
void test_actions_ack_promotes_the_pending_response(void)
{
  /* Two goals back to back: the first is accepted at once, the second
   * waits behind it because the action is busy. */
  const uint8_t first[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t second[] = {0x04u, 0x01u, 0x01u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t accepted[] = {0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t second_ack[] = {0x08u, 0x01u};
  const uint8_t host_ack[] = {0x08u, 0x00u};
  const uint8_t second_busy[] = {0x05u, 0x01u, 0x01u, 0x02u};

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, first, sizeof first);
  feed_host(8, 1, second, sizeof second);
  /* The ack frees the first answer and promotes the waiting second. */
  feed_host(6, 0, host_ack, sizeof host_ack);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(1, 8, 1, accepted, sizeof accepted);
  assert_tx(2, 6, 1, second_ack, sizeof second_ack);
  assert_tx(3, 8, 2, second_busy, sizeof second_busy);
}

/* covers: REL-2 */
void test_actions_giveup_promotes_the_pending_response(void)
{
  /* Two goals back to back: the second waits while the first is out. */
  const uint8_t first[] = {0x04u, 0x00u, 0x00u, 0x00u, 0x05u, 0x00u, 0x00u, 0x00u};
  const uint8_t second[] = {0x04u, 0x01u, 0x01u, 0x00u, 0x06u, 0x00u, 0x00u, 0x00u};
  const uint8_t second_busy[] = {0x05u, 0x01u, 0x01u, 0x02u};
  const uint8_t empty[1] = {0u};
  const r2s_framer_counters_t *count;

  configure();
  resolve_walk();
  connect();
  fake_port_tx_clear();
  feed_host(8, 0, first, sizeof first);
  feed_host(8, 1, second, sizeof second);
  /* Three retries of the first answer while the link stays alive. */
  for (uint16_t retry = 1u; retry <= 3u; retry++) {
    fake_port_advance(500);
    feed_host(4, (uint8_t)(retry - 1u), empty, 0);
  }
  TEST_ASSERT_EQUAL_UINT16(9, fake_port_tx_frame_count());
  /* Spent and counted: the drop moves the second answer up. */
  fake_port_advance(500);
  feed_host(4, 3, empty, 0);
  TEST_ASSERT_EQUAL_UINT16(11, fake_port_tx_frame_count());
  assert_tx(9, 8, 5, second_busy, sizeof second_busy);
  count = r2s_framer_counters();
  TEST_ASSERT_EQUAL_UINT16(1, count->dropped_frames);
}

/* covers: ACT-7 */
void test_actions_reset_clears_state_status_and_seq(void)
{
  configure();
  resolve_walk();
  connect();
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_STATUS_OK, r2s_actions_status(0));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_actions_answer_goal(0u, 0u, R2S_ACT_ACCEPTED));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_EXECUTING, r2s_actions_state(0));
  r2s_test_reset();
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_IDLE, r2s_actions_state(0));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_actions_goal_seq(0));
  TEST_ASSERT_EQUAL_UINT8(R2S_ACT_WALK_UNKNOWN, r2s_actions_status(0));
}

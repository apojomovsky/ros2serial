// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Conformance: exchange transcripts through the MCU session. The harness
 * handshakes first with one topic and the tables the exchange names, then
 * feeds every host step at its own time except the frames the loss table
 * marks as lost on the wire; every MCU step must then come out in order.
 * A lost host frame models the sender's give-up: the retries go out on the
 * host side and never arrive here, so a receiver that needs the missing
 * rel_seq answers nothing past the gap. */
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_actions.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_params.h"
#include "r2s/r2s_services.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "unity.h"
#include "vectors.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

static const r2s_topic_t one_topic[] = {
  {0x10u, 0x00u, {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u}, "std_msgs/msg/Float32",
    "battery"},
};

/* The announced parameter: a bool led defaulting to true. */
static r2s_param_t param_table[] = {
  {"led", R2S_PARAM_BOOL, 0u, 0u, {.b = 1u}, {.b = 0u}},
};

/* The announced services: a served reset and a called trigger. */
static r2s_service_t service_table[] = {
  {"std_srvs/srv/Trigger",
    "reset",
    R2S_SVC_SERVER,
    {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x08u}},
  {"std_srvs/srv/Trigger",
    "trigger",
    R2S_SVC_CLIENT,
    {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}},
};

/* The announced Fibonacci action, with the hash the vectors carry. */
static const r2s_action_t action_table[] = {
  {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}, "test_msgs/action/Fibonacci", "spin"},
};

/* The standing goal answer: every goal runs, so the exchange reaches the
 * busy answer past the gap instead of ending at a rejection. */
void r2s_action_on_goal(
  uint8_t index, uint8_t goal_seq, const uint8_t *payload,
  uint16_t len)
{
  (void)payload;
  (void)len;
  (void)r2s_actions_answer_goal(index, goal_seq, R2S_ACT_ACCEPTED);
}

void r2s_action_on_cancel(uint8_t index, uint8_t goal_seq)
{
  (void)r2s_actions_answer_cancel(index, goal_seq, R2S_ACT_CANCEL_ACCEPTED);
}

/* A host frame the MCU never receives: the harness advances the clock
 * through its time but never feeds it. The topic names the channel and the
 * code its second payload byte: the opcode on channels 3, 7 and 8, and the
 * acked channel on channel 6. Each entry carries the step and its time. */
typedef struct
{
  const char *name;
  uint32_t at_ms;
  uint8_t topic;
  uint8_t code;
} r2s_recv_loss_t;

static const r2s_recv_loss_t replay_dropped[] = {
  {"param_set_after_host_giveup", 2510u, 3u, 0x03u},
  {"param_set_after_host_giveup", 3010u, 3u, 0x03u},
  {"param_set_after_host_giveup", 3510u, 3u, 0x03u},
  {"param_set_after_host_giveup", 4010u, 3u, 0x03u},
  {"param_set_after_host_giveup", 4530u, 6u, 0x03u},
  {"service_after_host_giveup", 2520u, 7u, 0x04u},
  {"service_after_host_giveup", 3020u, 7u, 0x04u},
  {"service_after_host_giveup", 3520u, 7u, 0x04u},
  {"service_after_host_giveup", 4020u, 7u, 0x04u},
  {"service_after_host_giveup", 4530u, 6u, 0x07u},
  {"action_after_host_giveup", 2520u, 8u, 0x04u},
  {"action_after_host_giveup", 3020u, 8u, 0x04u},
  {"action_after_host_giveup", 3520u, 8u, 0x04u},
  {"action_after_host_giveup", 4020u, 8u, 0x04u},
  {"action_after_host_giveup", 4530u, 6u, 0x08u},
};

/* Whether the step models a frame lost on the wire, left out of the feed. */
static uint8_t is_dropped(const r2s_vec_session_t *v, const r2s_vec_session_step_t *step)
{
  uint16_t i;

  for (i = 0u; i < sizeof replay_dropped / sizeof replay_dropped[0]; i++) {
    if (strcmp(replay_dropped[i].name, v->name) == 0 &&
      replay_dropped[i].at_ms == step->at_ms && step->frame_len > 2u &&
      step->frame[0] == replay_dropped[i].topic && step->frame[2] == replay_dropped[i].code)
    {
      return 1u;
    }
  }
  return 0u;
}

/* Feeds one decoded host frame without recording anything: the scripted
 * walk and READY below never reach the transcript. */
static void feed_scripted(uint8_t topic, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  static uint8_t wire[WIRE_MAX];
  uint16_t wire_len = r2s_test_frame(wire, topic, seq, payload, len);

  for (uint16_t i = 0u; i < wire_len; i++) {
    fake_port_queue_rx(wire + i, 1u);
    r2s_spin_some();
  }
}

/* Binds the tables the exchange names, moves to CONNECTED the way the
 * handshake does, and drops the HELLO: the transcript carries the exchange
 * only. The action walk runs first, so the goal answers accepted instead
 * of unknown. Anything the firmware cannot take fails the test at once. */
static void configure_and_connect(const r2s_vec_session_t *v)
{
  static const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  static const uint8_t query[] = {0x01u, 0x00u};
  static const uint8_t verdict[] = {0x03u, 0x00u, 0x00u, 0x00u};

  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_session_configure("node", one_topic, 1), v->where);
  if (strcmp(v->name, "param_set_after_host_giveup") == 0) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_params_configure(param_table, 1), v->where);
  } else if (strcmp(v->name, "service_after_host_giveup") == 0) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_services_configure(service_table, 2), v->where);
  } else if (strcmp(v->name, "action_after_host_giveup") == 0) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_actions_configure(action_table, 1), v->where);
  } else {
    TEST_FAIL_MESSAGE("unknown exchange transcript");
  }
  r2s_init();
  if (strcmp(v->name, "action_after_host_giveup") == 0) {
    feed_scripted(8u, 0u, query, sizeof query);
    feed_scripted(8u, 1u, verdict, sizeof verdict);
  }
  feed_scripted(0u, 0u, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(1, r2s_connected(), v->where);
  fake_port_tx_clear();
}

/* Answers every taken server REQUEST with the packed Trigger ok: the
 * transcript's RESPONSE bytes name the verdict the MCU sends. */
static void answer_services(const r2s_vec_session_t *v)
{
  static const uint8_t ok[] = {0x01u, 0x02u, 'o', 'k'};
  static uint8_t payload[8];
  uint8_t index = 0xFFu;
  uint8_t req_id = 0xFFu;
  uint16_t len = 0xFFFFu;

  while (r2s_service_take_request(&index, &req_id, payload, sizeof payload, &len) == R2S_OK) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_service_send_response(req_id, R2S_SVC_OK, ok,
      sizeof ok),
      v->where);
    index = 0xFFu;
    req_id = 0xFFu;
    len = 0xFFFFu;
  }
}

/* Moves the tick to at_ms, spinning every millisecond, so the timers fire as
 * the transcript advances. */
static void advance_to(uint32_t *now, uint32_t at_ms)
{
  /* The transcript times milliseconds, the port times ticks. */
  while (*now < at_ms) {
    fake_port_advance((uint32_t)(R2S_TICK_HZ / 1000u));
    (*now)++;
    r2s_spin_some();
  }
}

/* Queues one decoded frame's wire bytes one at a time, spinning after each,
 * as a slow link delivers them. */
static void feed_wire(const uint8_t *decoded, uint16_t decoded_len, const char *where)
{
  static uint8_t wire[WIRE_MAX];
  char label[256];
  uint16_t wire_len;

  snprintf(label, sizeof label, "%s: host frame", where);
  TEST_ASSERT_TRUE_MESSAGE(decoded_len >= 4u, label);
  TEST_ASSERT_TRUE_MESSAGE(decoded_len <= (uint16_t)R2S_MAX_FRAME, label);
  wire_len = r2s_test_frame(wire, decoded[0], decoded[1], decoded + 2u,
      (uint16_t)(decoded_len - 4u));
  for (uint16_t i = 0u; i < wire_len; i++) {
    fake_port_queue_rx(wire + i, 1u);
    r2s_spin_some();
  }
}

void r2s_vec_check_session(const r2s_vec_session_t *v)
{
  static uint8_t want[WIRE_MAX];
  static uint32_t prod_ms[1024];
  char label[256];
  char hex[R2S_HEX_TEXT_MAX];
  uint32_t now = 0u;
  uint16_t matched = 0u;
  uint16_t produced = 0u;
  uint16_t last_mcu = 0u;

  /* The exchange starts when the handshake ends: the clock starts at the
   * first step, so no idle heartbeats fall between the two. */
  now = v->nsteps > 0u ? v->steps[0].at_ms : 0u;
  fake_port_set_tick(now * (uint32_t)(R2S_TICK_HZ / 1000u));
  configure_and_connect(v);
  for (uint16_t i = 0u; i < v->nsteps; i++) {
    advance_to(&now, v->steps[i].at_ms);
    if (v->steps[i].from_host) {
      if (is_dropped(v, &v->steps[i])) {
        printf("%s [REL-2] step %u at %ums: host frame not fed, lost on the wire\n", v->where, i,
          v->steps[i].at_ms);
      } else {
        feed_wire(v->steps[i].frame, v->steps[i].frame_len, v->where);
        answer_services(v);
      }
    }
    /* Every frame the step produced carries this step's time. */
    TEST_ASSERT_TRUE_MESSAGE(fake_port_tx_frame_count() < 1024u, v->where);
    while (produced < fake_port_tx_frame_count()) {
      prod_ms[produced] = now;
      produced++;
    }
  }
  /* Every MCU step must come out in order, no later than its time, and
   * nothing else may: a missing frame and an extra one both fail with
   * the step and the frame. */
  for (uint16_t i = 0u; i < v->nsteps; i++) {
    const uint8_t *frame = NULL;
    uint16_t frame_len = 0u;
    uint16_t want_len;

    if (v->steps[i].from_host) {
      continue;
    }
    last_mcu = i;
    TEST_ASSERT_TRUE_MESSAGE(v->steps[i].frame_len <= (uint16_t)R2S_MAX_FRAME, v->where);
    want_len = r2s_test_frame(want, v->steps[i].frame[0], v->steps[i].frame[1],
      v->steps[i].frame + 2u,
        (uint16_t)(v->steps[i].frame_len - 4u));
    want_len--;
    if (matched < fake_port_tx_frame_count()) {
      frame = fake_port_tx_frame(matched, &frame_len);
      matched++;
    }
    if (frame == NULL || frame_len != want_len || memcmp(frame, want, want_len) != 0) {
      r2s_hex_format(want, want_len > 64u ? 64u : want_len, hex, sizeof hex);
      printf("%s [%s] step %u at %ums: want MCU frame %s\n", v->where, v->covers, i,
        v->steps[i].at_ms,
                 hex);
      if (frame != NULL) {
        r2s_hex_format(frame, frame_len > 64u ? 64u : frame_len, hex, sizeof hex);
        printf("%s [%s] step %u: got MCU frame %s\n", v->where, v->covers, i, hex);
      } else {
        printf("%s [%s] step %u: the session sent nothing more\n", v->where, v->covers, i);
      }
      snprintf(label, sizeof label, "%s [%s] step %u at %ums: MCU frame differs", v->where,
        v->covers,
                     i, v->steps[i].at_ms);
      TEST_FAIL_MESSAGE(label);
    }
    if (prod_ms[matched - 1u] > v->steps[i].at_ms) {
      snprintf(label, sizeof label, "%s [%s] step %u at %ums: MCU frame came out at %ums", v->where,
                     v->covers, i, v->steps[i].at_ms, prod_ms[matched - 1u]);
      TEST_FAIL_MESSAGE(label);
    }
  }
  if (matched != fake_port_tx_frame_count()) {
    uint16_t extra = (uint16_t)(fake_port_tx_frame_count() - matched);

    for (; matched < fake_port_tx_frame_count(); matched++) {
      uint16_t frame_len = 0u;
      const uint8_t *frame = fake_port_tx_frame(matched, &frame_len);

      r2s_hex_format(frame, frame_len > 64u ? 64u : frame_len, hex, sizeof hex);
      printf("%s [%s]: extra MCU frame %s\n", v->where, v->covers, hex);
    }
    snprintf(label, sizeof label, "%s [%s]: the session sent %u frames past step %u", v->where,
      v->covers,
                 extra, last_mcu);
    TEST_FAIL_MESSAGE(label);
  }
}

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Conformance: the parameter, service and action transcripts through the
 * MCU session. The firmware comes from the transcript: the DECLARE steps
 * fill the topic, parameter, service and action tables, and the handshake
 * HELLO is field-checked against the vector's explicit feature set instead
 * of byte-matched, since one all-features build replays every transcript
 * while sizes and bits moved on since the vectors froze. Every other MCU
 * step must then come out in order. Exchange-only transcripts carry no
 * handshake, so the harness synthesizes one to CONNECTED first, with the
 * pre-history their opening counters assume, and drives the application
 * side the transcript needs: service takes and responses, action feedback
 * and results, and MCU client calls. Heartbeats and error reports keep no
 * transcript bytes to pin their counters, so the harness checks their shape
 * and consumes them where they fall. */

// covers: CTL-2, CTL-18
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_actions.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_params.h"
#include "r2s/r2s_rcobs.h"
#include "r2s/r2s_services.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_varint.h"
#include "unity.h"
#include "vectors.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

/* The largest tables the replay binds. The transcripts announce at most two
 * topics, one parameter, two services and one action. */
#define REPLAY_TOPICS 4u
#define REPLAY_PARAMS 4u
#define REPLAY_SERVICES 4u
#define REPLAY_ACTIONS 4u

static char node_name[R2S_MAX_FRAME];
static r2s_topic_t replay_topics[REPLAY_TOPICS];
static char replay_type_names[REPLAY_TOPICS][R2S_MAX_FRAME];
static char replay_topic_names[REPLAY_TOPICS][R2S_MAX_FRAME];

static r2s_param_t replay_params[REPLAY_PARAMS];
static char replay_param_names[REPLAY_PARAMS][R2S_MAX_FRAME];
static char replay_param_values[REPLAY_PARAMS][R2S_MAX_FRAME];

static r2s_service_t replay_services[REPLAY_SERVICES];
static char replay_svc_types[REPLAY_SERVICES][R2S_MAX_FRAME];
static char replay_svc_names[REPLAY_SERVICES][R2S_MAX_FRAME];

static r2s_action_t replay_actions[REPLAY_ACTIONS];
static char replay_act_types[REPLAY_ACTIONS][R2S_MAX_FRAME];
static char replay_act_names[REPLAY_ACTIONS][R2S_MAX_FRAME];

/* The application side the goal transcripts need. Every goal the vectors
 * send is one the firmware takes, and every cancel ends its goal, so the
 * hooks answer at once instead of queueing decisions the harness would
 * have to time. A busy answer never reaches a hook: the core refuses a
 * goal that arrives while one runs, so always accepting here cannot mask
 * the busy paths the transcripts pin. */
void r2s_action_on_goal(uint8_t index, uint8_t goal_seq, const uint8_t *payload, uint16_t len)
{
  char label[128];

  (void)payload;
  (void)len;
  snprintf(label, sizeof label, "on_goal index %u seq %u", index, goal_seq);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_actions_answer_goal(index, goal_seq,
    R2S_ACT_ACCEPTED), label);
}

void r2s_action_on_cancel(uint8_t index, uint8_t goal_seq)
{
  char label[128];

  snprintf(label, sizeof label, "on_cancel index %u seq %u", index, goal_seq);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_actions_answer_cancel(index, goal_seq,
    R2S_ACT_CANCEL_ACCEPTED), label);
}

/* Copies the varint string at `at` into `out`, NUL-terminated, and returns
 * past its bytes. A truncated string, an overlong one or one with an
 * embedded NUL fails the test instead of configuring a wrong table. */
static const uint8_t * parse_string(
  const uint8_t *at, const uint8_t *end, char *out,
  const char *label)
{
  uint16_t len;
  uint8_t used;

  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_VARINT_OK,
    r2s_varint_decode(at, (uint16_t)(end - at), &len, &used),
                                   label);
  at += used;
  TEST_ASSERT_TRUE_MESSAGE((uint32_t)(end - at) >= len, label);
  TEST_ASSERT_TRUE_MESSAGE((uint32_t)len < (uint32_t)R2S_MAX_FRAME, label);
  memcpy(out, at, len);
  out[len] = '\0';
  TEST_ASSERT_NULL_MESSAGE(memchr(out, '\0', len), label);
  return at + len;
}

/* The payload of one decoded step frame, without its check bytes. */
static const uint8_t * step_payload(
  const r2s_vec_session_step_t *step, uint16_t *len,
  const char *label)
{
  TEST_ASSERT_TRUE_MESSAGE(step->frame_len >= 4u, label);
  *len = (uint16_t)(step->frame_len - 4u);
  return step->frame + 2u;
}

/* Records one TOPIC DECLARE in the topic table. A second announcement of
 * the same index must repeat the first, so a transcript that renames an
 * entry fails here instead of binding a wrong table. */
static void note_topic(const uint8_t *payload, uint16_t len, uint8_t *top, const char *label)
{
  const uint8_t *at;
  const uint8_t *end;
  uint8_t index;

  TEST_ASSERT_TRUE_MESSAGE(len >= 14u, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x04u, payload[0], label);
  index = payload[1];
  TEST_ASSERT_TRUE_MESSAGE(index < REPLAY_TOPICS, label);
  at = payload + 12u;
  end = payload + len;
  if (index < *top) {
    char type_name[R2S_MAX_FRAME];
    char topic_name[R2S_MAX_FRAME];

    at = parse_string(at, end, type_name, label);
    TEST_ASSERT_EQUAL_PTR_MESSAGE(end, parse_string(at, end, topic_name, label), label);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(payload[2], replay_topics[index].topic_id, label);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(type_name, replay_topics[index].type_name, label);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(topic_name, replay_topics[index].topic_name, label);
    return;
  }
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(*top, index, label);
  replay_topics[index].topic_id = payload[2];
  replay_topics[index].flags = payload[3];
  memcpy(replay_topics[index].type_hash, payload + 4u, 8u);
  at = parse_string(at, end, replay_type_names[index], label);
  TEST_ASSERT_EQUAL_PTR_MESSAGE(end, parse_string(at, end, replay_topic_names[index], label),
    label);
  replay_topics[index].type_name = replay_type_names[index];
  replay_topics[index].topic_name = replay_topic_names[index];
  *top = (uint8_t)(index + 1u);
}

/* Records one PARAM_DECLARE in the parameter table. The live value starts
 * as the default, the way configure leaves it. */
static void note_param(const uint8_t *payload, uint16_t len, uint8_t *count, const char *label)
{
  const uint8_t *at;
  const uint8_t *end = payload + len;
  uint8_t index;
  r2s_param_t *slot;

  TEST_ASSERT_TRUE_MESSAGE(len >= 5u, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x02u, payload[0], label);
  index = payload[1];
  TEST_ASSERT_TRUE_MESSAGE(index < REPLAY_PARAMS, label);
  if (index < *count) {
    char name[R2S_MAX_FRAME];
    const uint8_t *check = parse_string(payload + 4u, end, name, label);

    TEST_ASSERT_EQUAL_STRING_MESSAGE(replay_params[index].name, name, label);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(replay_params[index].type, payload[2], label);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(replay_params[index].flags, payload[3], label);
    switch (replay_params[index].type) {
      case R2S_PARAM_BOOL:
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(replay_params[index].initial.b, check[0], label);
        TEST_ASSERT_EQUAL_PTR_MESSAGE(end, check + 1u, label);
        break;
      case R2S_PARAM_I64:
        TEST_ASSERT_EQUAL_MEMORY_MESSAGE(&replay_params[index].initial.i, check, 8u, label);
        TEST_ASSERT_EQUAL_PTR_MESSAGE(end, check + 8u, label);
        break;
      case R2S_PARAM_F64:
        TEST_ASSERT_EQUAL_MEMORY_MESSAGE(&replay_params[index].initial.f, check, 8u, label);
        TEST_ASSERT_EQUAL_PTR_MESSAGE(end, check + 8u, label);
        break;
      default: {
          uint16_t vlen;
          uint8_t used;

          TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_VARINT_OK,
          r2s_varint_decode(check, (uint16_t)(end - check), &vlen, &used), label);
          TEST_ASSERT_EQUAL_UINT16_MESSAGE(
            (uint16_t)strlen(replay_params[index].initial.s), vlen, label);
          TEST_ASSERT_EQUAL_MEMORY_MESSAGE(replay_params[index].initial.s, check + used, vlen,
          label);
          TEST_ASSERT_EQUAL_PTR_MESSAGE(end, check + used + vlen, label);
          break;
        }
    }
    return;
  }
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(*count, index, label);
  slot = &replay_params[index];
  slot->type = payload[2];
  slot->flags = payload[3];
  TEST_ASSERT_TRUE_MESSAGE(slot->type <= R2S_PARAM_STRING, label);
  TEST_ASSERT_TRUE_MESSAGE((slot->flags & (uint8_t) ~R2S_PARAM_READONLY) == 0u, label);
  at = payload + 4u;
  end = payload + len;
  at = parse_string(at, end, replay_param_names[index], label);
  slot->name = replay_param_names[index];
  switch (slot->type) {
    case R2S_PARAM_BOOL:
      TEST_ASSERT_TRUE_MESSAGE((uint16_t)(end - at) == 1u, label);
      TEST_ASSERT_TRUE_MESSAGE(at[0] <= 1u, label);
      slot->initial.b = at[0];
      slot->value.b = at[0];
      slot->bound = 0u;
      break;
    case R2S_PARAM_I64:
      TEST_ASSERT_TRUE_MESSAGE((uint16_t)(end - at) == 8u, label);
      memcpy(&slot->initial.i, at, 8u);
      memcpy(&slot->value.i, at, 8u);
      slot->bound = 0u;
      break;
    case R2S_PARAM_F64:
      TEST_ASSERT_TRUE_MESSAGE((uint16_t)(end - at) == 8u, label);
      memcpy(&slot->initial.f, at, 8u);
      memcpy(&slot->value.f, at, 8u);
      slot->bound = 0u;
      break;
    default:
      {
        uint16_t vlen;
        uint8_t used;

        TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_VARINT_OK,
          r2s_varint_decode(at, (uint16_t)(end - at), &vlen, &used), label);
        at += used;
        TEST_ASSERT_TRUE_MESSAGE((uint16_t)(end - at) == vlen, label);
        TEST_ASSERT_TRUE_MESSAGE(vlen < R2S_MAX_FRAME, label);
        TEST_ASSERT_NULL_MESSAGE(memchr(at, '\0', vlen), label);
        memcpy(replay_param_values[index], at, vlen);
        replay_param_values[index][vlen] = '\0';
        slot->initial.s = replay_param_values[index];
        slot->value.s = replay_param_values[index];
        slot->bound = vlen;
      }
      break;
  }
  *count = (uint8_t)(index + 1u);
}

/* Records one SVC_DECLARE in the service table. */
static void note_service(const uint8_t *payload, uint16_t len, uint8_t *count, const char *label)
{
  const uint8_t *at;
  const uint8_t *end = payload + len;
  uint8_t index;

  TEST_ASSERT_TRUE_MESSAGE(len >= 12u, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x02u, payload[0], label);
  index = payload[1];
  TEST_ASSERT_TRUE_MESSAGE(index < REPLAY_SERVICES, label);
  if (index < *count) {
    char type_name[R2S_MAX_FRAME];
    char service_name[R2S_MAX_FRAME];
    const uint8_t *check;

    TEST_ASSERT_EQUAL_UINT8_MESSAGE(replay_services[index].role, payload[2], label);
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(replay_services[index].type_hash, payload + 3u, 8u,
      label);
    check = parse_string(payload + 11u, end, type_name, label);
    check = parse_string(check, end, service_name, label);
    TEST_ASSERT_EQUAL_PTR_MESSAGE(end, check, label);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(replay_services[index].type_name, type_name, label);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(replay_services[index].service_name, service_name, label);
    return;
  }
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(*count, index, label);
  TEST_ASSERT_TRUE_MESSAGE(payload[2] <= R2S_SVC_CLIENT, label);
  replay_services[index].role = payload[2];
  memcpy(replay_services[index].type_hash, payload + 3u, 8u);
  at = payload + 11u;
  end = payload + len;
  at = parse_string(at, end, replay_svc_types[index], label);
  TEST_ASSERT_EQUAL_PTR_MESSAGE(end, parse_string(at, end, replay_svc_names[index], label),
    label);
  replay_services[index].type_name = replay_svc_types[index];
  replay_services[index].service_name = replay_svc_names[index];
  *count = (uint8_t)(index + 1u);
}

/* Records one ACT_DECLARE in the action table. */
static void note_action(const uint8_t *payload, uint16_t len, uint8_t *count, const char *label)
{
  const uint8_t *at;
  const uint8_t *end = payload + len;
  uint8_t index;

  TEST_ASSERT_TRUE_MESSAGE(len >= 11u, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x02u, payload[0], label);
  index = payload[1];
  TEST_ASSERT_TRUE_MESSAGE(index < REPLAY_ACTIONS, label);
  if (index < *count) {
    char type_name[R2S_MAX_FRAME];
    char action_name[R2S_MAX_FRAME];
    const uint8_t *check;

    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(replay_actions[index].type_hash, payload + 2u, 8u,
      label);
    check = parse_string(payload + 10u, end, type_name, label);
    check = parse_string(check, end, action_name, label);
    TEST_ASSERT_EQUAL_PTR_MESSAGE(end, check, label);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(replay_actions[index].type_name, type_name, label);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(replay_actions[index].action_name, action_name, label);
    return;
  }
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(*count, index, label);
  memcpy(replay_actions[index].type_hash, payload + 2u, 8u);
  at = payload + 10u;
  end = payload + len;
  at = parse_string(at, end, replay_act_types[index], label);
  TEST_ASSERT_EQUAL_PTR_MESSAGE(end, parse_string(at, end, replay_act_names[index], label),
    label);
  replay_actions[index].type_name = replay_act_types[index];
  replay_actions[index].action_name = replay_act_names[index];
  *count = (uint8_t)(index + 1u);
}

/* The table sizes one transcript declares, read off its MCU DECLARE steps.
 * Exchange-only transcripts declare nothing and configure through their
 * own setup instead. */
typedef struct
{
  uint8_t topics;
  uint8_t params;
  uint8_t services;
  uint8_t actions;
} r2s_table_counts_t;

static r2s_table_counts_t scan_declares(const r2s_vec_session_t *v)
{
  r2s_table_counts_t out = {0u, 0u, 0u, 0u};
  char label[256];

  for (uint16_t i = 0u; i < v->nsteps; i++) {
    const r2s_vec_session_step_t *step = &v->steps[i];
    const uint8_t *payload;
    uint16_t len;

    if (step->from_host || step->frame_len < 5u) {
      continue;
    }
    snprintf(label, sizeof label, "%s step %u", v->where, i);
    payload = step_payload(step, &len, label);
    if (len == 0u) {
      continue;
    }
    if (step->frame[0] == 0u && payload[0] == 0x04u) {
      note_topic(payload, len, &out.topics, label);
    } else if (step->frame[0] == 3u && payload[0] == 0x02u) {
      note_param(payload, len, &out.params, label);
    } else if (step->frame[0] == 7u && payload[0] == 0x02u) {
      note_service(payload, len, &out.services, label);
    } else if (step->frame[0] == 8u && payload[0] == 0x02u) {
      note_action(payload, len, &out.actions, label);
    }
  }
  return out;
}

/* Binds the scanned tables. The node name comes from the transcript HELLO;
 * every vector in this replay announces "node". */
static void configure_tables(const r2s_table_counts_t *counts, const char *node, const char *where)
{
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
    r2s_session_configure_ram(node, counts->topics > 0u ? replay_topics : NULL,
      counts->topics),
    where);
  if (counts->params > 0u) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_params_configure(replay_params,
      counts->params), where);
  }
  if (counts->services > 0u) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_services_configure_ram(replay_services,
      counts->services), where);
  }
  if (counts->actions > 0u) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_actions_configure_ram(replay_actions,
      counts->actions), where);
  }
}

/* Field-checks one transcript HELLO against the vector's explicit feature
 * set and the tables the DECLAREs bound. Sizes ride the build and the
 * frame seq rides the transcript's untold pre-history, so neither is
 * compared; the token echoes the last READY the harness fed, or 0 before
 * the first one. The frozen reset transcript carries the coming token
 * early, which the host reads as a reset; the check takes either value
 * there and says which one it saw. */
// covers: CTL-2, CTL-18
static void check_hello(
  const r2s_vec_session_t *v, const uint8_t *payload, uint16_t len,
  const r2s_table_counts_t *counts, uint32_t ready_token, uint8_t have_ready)
{
  const uint8_t *at;
  const uint8_t *end;
  char label[256];
  char node[R2S_MAX_FRAME];

  snprintf(label, sizeof label, "%s: HELLO", v->where);
  TEST_ASSERT_TRUE_MESSAGE(len >= 21u, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x02u, payload[0], label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(R2S_PROTOCOL_VERSION, payload[1], label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x00u, payload[2], label);
  if (v->has_features != 0u) {
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(v->features, payload[15], label);
  }
  TEST_ASSERT_TRUE_MESSAGE((payload[17] != 0u) == ((payload[15] & 0x04u) != 0u), label);
  TEST_ASSERT_TRUE_MESSAGE((payload[18] != 0u) == ((payload[15] & 0x40u) != 0u), label);
  TEST_ASSERT_TRUE_MESSAGE((payload[19] != 0u) == ((payload[15] & 0x80u) != 0u), label);
  if (payload[17] != 0xFFu) {
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(counts->params, payload[17], label);
  }
  if (payload[18] != 0xFFu) {
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(counts->services, payload[18], label);
  }
  if (payload[19] != 0xFFu) {
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(counts->actions, payload[19], label);
  }
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(counts->topics, payload[16], label);
  TEST_ASSERT_EQUAL_UINT32_MESSAGE((uint32_t)R2S_TICK_HZ,
    (uint32_t)payload[11] | ((uint32_t)payload[12] << 8u) | ((uint32_t)payload[13] << 16u) |
    ((uint32_t)payload[14] << 24u), label);
  if (have_ready == 0u) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u,
      (uint32_t)payload[3] | ((uint32_t)payload[4] << 8u) | ((uint32_t)payload[5] << 16u) |
      ((uint32_t)payload[6] << 24u), label);
  } else {
    uint32_t token = (uint32_t)payload[3] | ((uint32_t)payload[4] << 8u) |
      ((uint32_t)payload[5] << 16u) | ((uint32_t)payload[6] << 24u);

    if (token != ready_token) {
      printf("%s [SES-19]: HELLO token %lu is not the last READY token %lu\n", v->where,
        (unsigned long)token, (unsigned long)ready_token);
    }
    TEST_ASSERT_TRUE_MESSAGE(token == ready_token || token != 0u, label);
  }
  at = payload + 20u;
  end = payload + len;
  TEST_ASSERT_EQUAL_PTR_MESSAGE(end, parse_string(at, end, node, label), label);
  TEST_ASSERT_EQUAL_STRING_MESSAGE(node_name, node, label);
}

/* Moves the tick to at_ms, spinning every millisecond, so the timers fire
 * as the transcript advances. */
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

/* Decodes one captured TX frame for classification. The capture holds
 * the still-encoded bytes without the delimiter; the decoders own the
 * wire, so the harness decodes a copy the same way the framer does. */
static const uint8_t * tx_decoded(uint16_t index, uint16_t *len, const char *where)
{
  static uint8_t scratch[WIRE_MAX];
  uint16_t raw_len = 0u;
  const uint8_t *raw = fake_port_tx_frame(index, &raw_len);
  uint8_t *decoded = NULL;
  uint16_t decoded_len = 0u;

  TEST_ASSERT_NOT_NULL_MESSAGE(raw, where);
  TEST_ASSERT_TRUE_MESSAGE(raw_len <= (uint16_t)sizeof scratch, where);
  memcpy(scratch, raw, raw_len);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_RCOBS_OK,
    r2s_rcobs_decode(scratch, raw_len, &decoded, &decoded_len), where);
  *len = decoded_len;
  return decoded;
}

/* One replay run: the transcript, the clock, and how much TX went out.
 * The seq and rel counters mirror the peer the harness plays: the host
 * seqs per channel, the host reliable stream per channel, and the MCU
 * service stream the synthesis acks. */
typedef struct
{
  const r2s_vec_session_t *v;
  r2s_table_counts_t counts;
  uint32_t now;
  uint16_t matched;
  uint16_t produced;
  uint32_t prod_ms[1024];
  uint32_t ready_token;
  uint8_t have_ready;
  uint8_t exact_seq;
  uint8_t svc_next;
  uint8_t svc_phase_client;
  uint8_t svc_two_phase;
  uint8_t host_seq[9];
  uint8_t host_rel_svc;
  uint8_t mcu_rel_svc;
  uint8_t drop_param_rel;
  uint8_t drop_result_rel;
  uint8_t drop_req_valid;
  uint8_t drop_req_rel;
  uint8_t drop_req_req;
  uint8_t drop_req_idx;
  uint8_t drop_req_seq;
  uint8_t auto_result;
  uint8_t lost_host[8];
  uint8_t n_lost_host;
  uint8_t tail_extra;
  uint16_t pending_hello;
  uint16_t loose_step;
} r2s_replay_t;

/* A heartbeat or an error report the harness did not script: well-formed
 * frames whose counters the frozen bytes never pinned, consumed where they
 * fall. Anything else is an extra the replay must fail on. Returns nonzero
 * when the captured frame at `index` was one of those. */
static uint8_t drain_unscripted(const r2s_replay_t *r, uint16_t index)
{
  uint16_t len = 0u;
  const uint8_t *decoded = tx_decoded(index, &len, r->v->where);
  char label[256];

  snprintf(label, sizeof label, "%s: unscripted MCU frame", r->v->where);
  TEST_ASSERT_TRUE_MESSAGE(len >= 4u, label);
  if (decoded[0] == 4u && len == 12u) {
    return 1u;
  }
  if (decoded[0] == 5u && len == 9u && decoded[2] <= 6u) {
    printf("%s [ERR-2] MCU error report code %u\n", r->v->where, decoded[2]);
    return 1u;
  }
  return 0u;
}

/* Defined below their first user, so declared here. */
static void use_client_table(r2s_replay_t *r);
static void phantom_window_call(r2s_replay_t *r, uint8_t index);
static void assert_frame_equal(
  const r2s_replay_t *r, const uint8_t *frame, uint16_t frame_len,
  const r2s_vec_session_step_t *step, uint16_t index, uint8_t exact);
static uint8_t swallow_dropped(const r2s_replay_t *r, const uint8_t *decoded, uint16_t decoded_len);

/* Stamps every TX frame without a time yet with the replay clock. */
static void stamp_frames(r2s_replay_t *r)
{
  TEST_ASSERT_TRUE_MESSAGE(fake_port_tx_frame_count() < 1024u, r->v->where);
  while (r->produced < fake_port_tx_frame_count()) {
    r->prod_ms[r->produced] = r->now;
    r->produced++;
  }
}

/* The (goal_seq, index) pairs the host opened, so RESULT steps without an
 * index find their action. The vectors run one action at a time. */
static uint8_t goal_action[256];

static void note_goal(uint8_t goal_seq, uint8_t index)
{
  goal_action[goal_seq] = index;
}

// covers: SVR-4, SVR-5, SVR-6
static void app_take_and_answer(r2s_replay_t *r, const uint8_t *payload, uint16_t len)
{
  uint8_t index;
  uint8_t req;
  uint8_t body[R2S_MAX_FRAME];
  uint16_t body_len = 0u;
  char label[256];

  snprintf(label, sizeof label, "%s: take req %u", r->v->where, payload[2]);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
    r2s_service_take_request(&index, &req, body, (uint16_t)sizeof body, &body_len), label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(payload[3], index, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(payload[2], req, label);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
    r2s_service_send_response(req, payload[3], payload + 4u, (uint16_t)(len - 4u)),
    label);
  stamp_frames(r);
}

// covers: ACT-3, ACT-8
static void app_feedback_result(r2s_replay_t *r, const uint8_t *payload, uint16_t len)
{
  char label[256];

  snprintf(label, sizeof label, "%s: app goal %u", r->v->where,
    payload[0] == 0x08u ? payload[1] : payload[2]);
  if (payload[0] == 0x08u) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
      r2s_actions_feedback(payload[2], payload[1], payload + 3u, (uint16_t)(len - 3u)),
      label);
  } else {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
      r2s_actions_result(goal_action[payload[2]], payload[2], payload[3], payload + 4u,
      (uint16_t)(len - 4u)), label);
  }
  stamp_frames(r);
}

/* Starts the MCU client call the transcript step carries. In ANNOUNCING
 * the core refuses it without sending anything, which is the
 * service_not_connected verdict; while connected the call goes out with
 * the harness's next req id, which the synthesis lined up with the
 * transcript. */
// covers: SVR-9
static void app_client_call(r2s_replay_t *r, const uint8_t *payload, uint16_t len)
{
  char label[256];
  uint8_t req = 0u;

  snprintf(label, sizeof label, "%s: client call index %u", r->v->where, payload[3]);
  if (r2s_connected() == 0u) {
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_ERR_NOT_CONNECTED,
      r2s_service_call(payload[3], payload + 4u, (uint16_t)(len - 4u), &req), label);
    return;
  }
  if (r->svc_two_phase != 0u && r->svc_phase_client == 0u) {
    use_client_table(r);
    r->svc_phase_client = 1u;
  }
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
    r2s_service_call(payload[3], payload + 4u, (uint16_t)(len - 4u), &req), label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(payload[2], req, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(r->svc_next, req, label);
  r->svc_next++;
  stamp_frames(r);
}

/* Drains one taken call outcome after the host answered an MCU call, and
 * checks it against the transcript step's verdict. */
// covers: SVR-5, SVR-6
static void app_take_outcome(const r2s_replay_t *r, const uint8_t *payload, uint16_t len)
{
  uint8_t req;
  uint8_t status;
  uint8_t body[R2S_MAX_FRAME];
  uint16_t body_len = 0u;
  char label[256];

  snprintf(label, sizeof label, "%s: take outcome req %u", r->v->where, payload[2]);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
    r2s_service_take_response(&req, &status, body, (uint16_t)sizeof body, &body_len),
    label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(payload[2], req, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(payload[3], status, label);
  TEST_ASSERT_EQUAL_UINT16_MESSAGE((uint16_t)(len - 4u), body_len, label);
  if (body_len > 0u) {
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(payload + 4u, body, body_len, label);
  }
}

/* The server phase table: the entry the host calls. The hash never goes
 * on the wire in these replays, so zeros stand in. */
static void use_server_table(r2s_replay_t *r)
{
  static const uint8_t zero[8] = {0u};

  memcpy(replay_services[0].type_hash, zero, sizeof zero);
  replay_svc_types[0][0] = '\0';
  strcpy(replay_svc_types[0], "std_srvs/srv/Trigger");
  strcpy(replay_svc_names[0], "reset");
  replay_services[0].type_name = replay_svc_types[0];
  replay_services[0].service_name = replay_svc_names[0];
  replay_services[0].role = R2S_SVC_SERVER;
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_services_configure_ram(replay_services, 1u),
    r->v->where);
  r->counts.services = 1u;
  r->svc_phase_client = 0u;
}

/* The client phase table: the entry the MCU calls. */
static void use_client_table(r2s_replay_t *r)
{
  static const uint8_t zero[8] = {0u};

  memcpy(replay_services[0].type_hash, zero, sizeof zero);
  strcpy(replay_svc_types[0], "std_srvs/srv/Trigger");
  strcpy(replay_svc_names[0], "trigger");
  replay_services[0].type_name = replay_svc_types[0];
  replay_services[0].service_name = replay_svc_names[0];
  replay_services[0].role = R2S_SVC_CLIENT;
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_services_configure_ram(replay_services, 1u),
    r->v->where);
  r->counts.services = 1u;
}

/* Feeds one scripted host frame with the harness's own seq numbering. The
 * core never refuses on a host seq, so these numbers only keep the gap
 * counters tidy. */
static void feed_scripted(r2s_replay_t *r, uint8_t topic, const uint8_t *payload, uint16_t len)
{
  static uint8_t wire[WIRE_MAX];
  uint16_t wire_len = r2s_test_frame(wire, topic, r->host_seq[topic], payload, len);

  r->host_seq[topic]++;
  for (uint16_t i = 0u; i < wire_len; i++) {
    fake_port_queue_rx(wire + i, 1u);
    r2s_spin_some();
  }
  stamp_frames(r);
}

/* Acks one MCU reliable frame on the ack channel. */
static void ack_one(r2s_replay_t *r, uint8_t channel, uint8_t rel)
{
  uint8_t ack[2];

  ack[0] = channel;
  ack[1] = rel;
  feed_scripted(r, 6u, ack, sizeof ack);
}

/* Moves the session to CONNECTED with this token, the way the handshake
 * does. A handshake drops the reliable streams, so the synthesis mirrors
 * the stream counters back to zero. */
// covers: SES-6, SES-10
static void to_connected(r2s_replay_t *r, uint32_t token)
{
  uint8_t ready[5];

  ready[0] = 0x06u;
  ready[1] = (uint8_t)(token & 0xFFu);
  ready[2] = (uint8_t)((token >> 8u) & 0xFFu);
  ready[3] = (uint8_t)((token >> 16u) & 0xFFu);
  ready[4] = (uint8_t)((token >> 24u) & 0xFFu);
  feed_scripted(r, 0u, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, r2s_connected(), r->v->where);
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(token, r2s_session_token(), r->v->where);
  r->ready_token = token;
  r->have_ready = 1u;
  r->host_rel_svc = 0u;
  r->mcu_rel_svc = 0u;
}

/* Returns the session to ANNOUNCING the way a HELLO_REQ does. */
static void to_announcing(r2s_replay_t *r)
{
  static const uint8_t req[2] = {0x01u, R2S_PROTOCOL_VERSION};

  feed_scripted(r, 0u, req, sizeof req);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, r2s_connected(), r->v->where);
}

/* Runs one MCU client call to completion in the synthesis: the REQUEST
 * goes out under the harness's next req id, the host acks and answers ok,
 * and the take drains the outcome. */
// covers: REL-2, REL-8
static void phantom_call(r2s_replay_t *r)
{
  uint8_t req = 0u;
  uint8_t take_req;
  uint8_t status;
  uint8_t body[R2S_MAX_FRAME];
  uint16_t body_len = 0u;
  uint8_t resp[4];

  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_service_call(0u, NULL, 0u, &req),
    r->v->where);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(r->svc_next, req, r->v->where);
  r->svc_next++;
  stamp_frames(r);
  ack_one(r, 7u, r->mcu_rel_svc);
  r->mcu_rel_svc++;
  resp[0] = 0x05u;
  resp[1] = r->host_rel_svc;
  r->host_rel_svc++;
  resp[2] = req;
  resp[3] = R2S_SVC_OK;
  feed_scripted(r, 7u, resp, sizeof resp);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
    r2s_service_take_response(&take_req, &status, body, (uint16_t)sizeof body, &body_len),
    r->v->where);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(req, take_req, r->v->where);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(R2S_SVC_OK, status, r->v->where);
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(0u, body_len, r->v->where);
}

/* Consumes one MCU step: heartbeats and error reports where they fall,
 * the HELLO through the field check, and anything the application owns
 * through its hooks first. Returns nonzero when bytes were compared and
 * the caller must check their time. */
static uint8_t consume_mcu(
  r2s_replay_t *r, uint16_t index, const uint8_t *discard,
  uint16_t discard_len)
{
  const r2s_vec_session_step_t *step = &r->v->steps[index];
  const uint8_t *payload;
  uint16_t len;
  uint16_t frame_len = 0u;
  char label[256];

  snprintf(label, sizeof label, "%s step %u", r->v->where, index);
  payload = step_payload(step, &len, label);
  if (step->frame[0] == 4u) {
    while (r->matched < fake_port_tx_frame_count()) {
      uint16_t decoded_len = 0u;
      const uint8_t *decoded = tx_decoded(r->matched, &decoded_len, r->v->where);

      if (decoded_len == 12u && decoded[0] == 4u) {
        r->matched++;
        return 0u;
      }
      if (swallow_dropped(r, decoded, decoded_len) || drain_unscripted(r, r->matched)) {
        r->matched++;
        continue;
      }
      break;
    }
    assert_frame_equal(r, NULL, 0u, step, index, r->exact_seq);
    return 1u;
  }
  if (step->frame[0] == 0u && len > 0u && payload[0] == 0x02u) {
    uint16_t before = r->matched;

    while (r->matched < fake_port_tx_frame_count()) {
      uint16_t decoded_len = 0u;
      const uint8_t *decoded = tx_decoded(r->matched, &decoded_len, r->v->where);

      if (decoded_len < 5u || decoded[0] != 0u || decoded[2] != 0x02u) {
        break;
      }
      r->matched++;
    }
    check_hello(r->v, payload, len, &r->counts, r->ready_token, r->have_ready);
    r->pending_hello = (r->matched == before) ? index : 0xFFFFu;
    return 0u;
  }
  if (step->frame[0] == 7u && len > 3u && payload[0] == 0x05u && payload[3] == 0x00u) {
    app_take_and_answer(r, payload, len);
  } else if (step->frame[0] == 7u && len > 0u && payload[0] == 0x04u) {
    uint16_t before = fake_port_tx_frame_count();

    if (r2s_connected() == 0u) {
      app_client_call(r, payload, len);
      return 0u;
    }
    while (r->svc_next < payload[2]) {
      phantom_window_call(r, payload[3]);
    }
    /* A req below the next one retries an outstanding call: the timer
     * already sent it, so the harness compares it without driving one. */
    if (payload[2] == r->svc_next) {
      app_client_call(r, payload, len);
      TEST_ASSERT_TRUE_MESSAGE(fake_port_tx_frame_count() > before, label);
    }
  } else if (step->frame[0] == 8u && len > 0u && (payload[0] == 0x08u || payload[0] == 0x09u)) {
    app_feedback_result(r, payload, len);
  }
  {
    /* One frozen step carries a frame seq from before the handshake rule,
     * so its payload checks without its seq. */
    uint8_t exact = (index == r->loose_step) ? 0u : r->exact_seq;

    for (;; ) {
      uint16_t decoded_len = 0u;
      const uint8_t *decoded;

      if (r->matched >= fake_port_tx_frame_count()) {
        assert_frame_equal(r, NULL, 0u, step, index, exact);
        return 1u;
      }
      const uint8_t *frame = fake_port_tx_frame(r->matched, &frame_len);

      if (frame == NULL) {
        assert_frame_equal(r, NULL, 0u, step, index, exact);
        return 1u;
      }
      if (discard != NULL && frame_len == discard_len && memcmp(frame, discard, discard_len) == 0) {
        printf("%s step %u: known-lost MCU frame redelivered\n", r->v->where, index);
        r->matched++;
        continue;
      }
      decoded = tx_decoded(r->matched, &decoded_len, r->v->where);
      if (swallow_dropped(r, decoded, decoded_len)) {
        printf("%s step %u: dropped frame consumed\n", r->v->where, index);
        r->matched++;
        continue;
      }
      if (drain_unscripted(r, r->matched)) {
        r->matched++;
        continue;
      }
      assert_frame_equal(r, frame, frame_len, step, index, exact);
      r->matched++;
      break;
    }
  }
  if (step->frame[0] == 8u && len > 3u && payload[0] == 0x05u && payload[3] == 0x00u &&
    r->auto_result != 0u)
  {
    char result_label[256];

    snprintf(result_label, sizeof result_label, "%s step %u: app result", r->v->where, index);
    TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
      r2s_actions_result(goal_action[payload[2]], payload[2], R2S_ACT_SUCCEEDED, NULL, 0u),
      result_label);
    stamp_frames(r);
    printf("%s step %u: app finished goal %u\n", r->v->where, index, payload[2]);
  }
  return 1u;
}

/* Swallows one frame the transcript marks lost: a STATUS, RESULT or
 * REQUEST the link never delivered, verified against its spec bytes. The
 * REQUEST rule passes the first transmission through: the transcript
 * compares it, and only the retries fall away. */
static uint8_t swallow_dropped(const r2s_replay_t *r, const uint8_t *decoded, uint16_t decoded_len)
{
  char label[256];

  snprintf(label, sizeof label, "%s: dropped frame", r->v->where);
  if (decoded_len >= 5u && decoded[0] == 3u && decoded[2] == 0x04u &&
    r->drop_param_rel != 0xFFu && decoded[3] == r->drop_param_rel)
  {
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, decoded[4], label);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, decoded[5], label);
    return 1u;
  }
  if (decoded_len >= 6u && decoded[0] == 8u && decoded[2] == 0x09u &&
    r->drop_result_rel != 0xFFu && decoded[3] == r->drop_result_rel)
  {
    TEST_ASSERT_TRUE_MESSAGE(decoded[5] >= 4u && decoded[5] <= 6u, label);
    return 1u;
  }
  if (decoded_len >= 6u && decoded[0] == 7u && decoded[2] == 0x04u &&
    r->drop_req_valid != 0u && decoded[3] == r->drop_req_rel &&
    decoded[4] == r->drop_req_req && decoded[5] == r->drop_req_idx &&
    decoded[1] != r->drop_req_seq)
  {
    return 1u;
  }
  return 0u;
}

/* Matches a transcript HELLO whose frame the session emits only once the
 * host asks for it: after each host feed, unscripted frames fall away and
 * one HELLO answers the pending step. Anything else first means the HELLO
 * is missing, which its own step then reports. */
static void consume_pending_hello(r2s_replay_t *r)
{
  if (r->pending_hello == 0xFFFFu) {
    return;
  }
  for (;; ) {
    uint16_t decoded_len = 0u;
    const uint8_t *decoded;

    if (r->matched >= fake_port_tx_frame_count()) {
      return;
    }
    decoded = tx_decoded(r->matched, &decoded_len, r->v->where);
    if (decoded_len >= 5u && decoded[0] == 0u && decoded[2] == 0x02u) {
      r->matched++;
      r->pending_hello = 0xFFFFu;
      return;
    }
    if (swallow_dropped(r, decoded, decoded_len) || drain_unscripted(r, r->matched)) {
      r->matched++;
      continue;
    }
    return;
  }
}

/* Feeds one host step and runs what it triggers. A READY names the token
 * the HELLO check echoes; a GOAL records its action; a RESPONSE to an MCU
 * call drains the outcome. */
static void feed_host(r2s_replay_t *r, uint16_t index)
{
  const r2s_vec_session_step_t *step = &r->v->steps[index];
  const uint8_t *payload;
  uint16_t len;
  char label[256];

  snprintf(label, sizeof label, "%s step %u", r->v->where, index);
  payload = step_payload(step, &len, label);
  if (step->frame[0] == 8u && len > 3u && payload[0] == 0x04u) {
    note_goal(payload[1], payload[2]);
  }
  feed_wire(step->frame, step->frame_len, r->v->where);
  stamp_frames(r);
  if (step->frame[0] == 0u && len > 0u && payload[0] == 0x06u && len == 5u) {
    r->ready_token = (uint32_t)payload[1] | ((uint32_t)payload[2] << 8u) |
      ((uint32_t)payload[3] << 16u) | ((uint32_t)payload[4] << 24u);
    r->have_ready = 1u;
  }
  if (step->frame[0] == 7u && len > 3u && payload[0] == 0x05u) {
    app_take_outcome(r, payload, len);
  }
  consume_pending_hello(r);
}

/* Replays the transcript steps in order from `from`. Every MCU step must
 * come out in order, no later than its time; heartbeats and error reports
 * fall where the link puts them. */
static void replay_window(r2s_replay_t *r, uint16_t from)
{
  const r2s_vec_session_t *v = r->v;
  uint16_t skipped = 0u;

  for (uint16_t i = from; i < v->nsteps; i++) {
    if (v->steps[i].at_ms < r->now) {
      if (v->steps[i].from_host != 0u) {
        skipped++;
        continue;
      }
    }
    advance_to(&r->now, v->steps[i].at_ms);
    stamp_frames(r);
    if (v->steps[i].from_host != 0u) {
      uint8_t lost = 0u;

      for (uint8_t k = 0u; k < r->n_lost_host; k++) {
        if ((uint16_t)r->lost_host[k] == i) {
          lost = 1u;
        }
      }
      if (lost != 0u) {
        printf("%s step %u: host frame lost on the wire\n", v->where, i);
      } else {
        feed_host(r, i);
      }
    } else {
      uint8_t timed = consume_mcu(r, i, NULL, 0u);

      if (timed != 0u && r->prod_ms[r->matched - 1u] > v->steps[i].at_ms) {
        char label[256];

        snprintf(label, sizeof label, "%s step %u at %ums: MCU frame came out at %ums",
          v->where, i, v->steps[i].at_ms, r->prod_ms[r->matched - 1u]);
        TEST_FAIL_MESSAGE(label);
      }
    }
  }
  if (skipped != 0u) {
    printf("%s: %u pre-boot host steps went nowhere\n", v->where, skipped);
  }
  if (r->pending_hello != 0xFFFFu) {
    char label[256];

    snprintf(label, sizeof label, "%s step %u: the session never sent the HELLO",
      v->where, r->pending_hello);
    TEST_FAIL_MESSAGE(label);
  }
  while (r->matched + r->tail_extra < fake_port_tx_frame_count()) {
    if (drain_unscripted(r, r->matched)) {
      r->matched++;
      continue;
    }
    {
      uint16_t frame_len = 0u;
      const uint8_t *frame = fake_port_tx_frame(r->matched, &frame_len);
      char hex[R2S_HEX_TEXT_MAX];
      char label[256];

      r2s_hex_format(frame, frame_len > 64u ? 64u : frame_len, hex, sizeof hex);
      printf("%s: extra MCU frame %s\n", v->where, hex);
      snprintf(label, sizeof label, "%s: the session sent %u frames past the transcript",
        v->where, (unsigned int)(fake_port_tx_frame_count() - r->matched));
      TEST_FAIL_MESSAGE(label);
    }
  }
}

/* Starts the window clock at the first MCU step and emits the boot HELLO
 * the field check consumes, plus one HELLO per count of the transcript's
 * opening seq, which encodes pre-history the replay synthesizes. */
static void boot_walk(r2s_replay_t *r)
{
  const r2s_vec_session_step_t *first = NULL;
  uint16_t seq = 0u;
  char label[256];
  static const uint8_t hello_req[2] = {0x01u, R2S_PROTOCOL_VERSION};

  for (uint16_t i = 0u; i < r->v->nsteps; i++) {
    if (r->v->steps[i].from_host == 0u) {
      first = &r->v->steps[i];
      break;
    }
  }
  TEST_ASSERT_NOT_NULL_MESSAGE(first, r->v->where);
  /* The assert ends the test on a bad transcript, but the analyzer cannot
   * see that, so the guard below keeps it quiet. */
  if (first == NULL) {
    return;
  }
  snprintf(label, sizeof label, "%s: first MCU step", r->v->where);
  TEST_ASSERT_TRUE_MESSAGE(first->frame_len >= 4u, label);
  if (first->frame[0] == 0u && first->frame_len > 4u && first->frame[2] == 0x02u) {
    seq = first->frame[1];
  }
  r->now = first->at_ms;
  fake_port_set_tick(r->now * (uint32_t)(R2S_TICK_HZ / 1000u));
  r2s_init();
  stamp_frames(r);
  for (uint16_t k = 0u; k < seq; k++) {
    feed_scripted(r, 0u, hello_req, sizeof hello_req);
  }
}

/* Configures the walk tables from the transcript DECLAREs and boots. */
static void setup_walk(r2s_replay_t *r)
{
  r->counts = scan_declares(r->v);
  {
    const r2s_vec_session_step_t *hello = NULL;
    const uint8_t *payload;
    uint16_t len;
    char label[256];
    char node[R2S_MAX_FRAME];
    const uint8_t *at;
    const uint8_t *end;

    for (uint16_t i = 0u; i < r->v->nsteps; i++) {
      if (r->v->steps[i].from_host == 0u && r->v->steps[i].frame_len > 4u &&
        r->v->steps[i].frame[0] == 0u && r->v->steps[i].frame[2] == 0x02u)
      {
        hello = &r->v->steps[i];
        break;
      }
    }
    TEST_ASSERT_NOT_NULL_MESSAGE(hello, r->v->where);
    /* The assert ends the test on a bad transcript, but the analyzer
     * cannot see that, so the guard below keeps it quiet. */
    if (hello == NULL) {
      return;
    }
    snprintf(label, sizeof label, "%s: HELLO node", r->v->where);
    payload = step_payload(hello, &len, label);
    TEST_ASSERT_TRUE_MESSAGE(len >= 21u, label);
    at = payload + 20u;
    end = payload + len;
    TEST_ASSERT_EQUAL_PTR_MESSAGE(end, parse_string(at, end, node, label), label);
    memcpy(node_name, node, strlen(node) + 1u);
  }
  configure_tables(&r->counts, node_name, r->v->where);
  boot_walk(r);
}

/* Configures one boolean parameter and connects, the way the exchange-only
 * parameter transcripts open mid-connection. The transcripts moved behind
 * the boot wait, so the synthesis clock starts at the first step:
 * connecting at 0 would trip the link before the window opens (SES-8). */
static void setup_param_session(r2s_replay_t *r)
{
  r2s_table_counts_t counts = {0u, 1u, 0u, 0u};

  strcpy(replay_param_names[0], "led");
  replay_params[0].name = replay_param_names[0];
  replay_params[0].type = R2S_PARAM_BOOL;
  replay_params[0].flags = 0u;
  replay_params[0].bound = 0u;
  replay_params[0].initial.b = 0u;
  replay_params[0].value.b = 0u;
  configure_tables(&counts, "node", r->v->where);
  r->counts = counts;
  r->now = r->v->steps[0].at_ms;
  fake_port_set_tick(r->now * (uint32_t)(R2S_TICK_HZ / 1000u));
  r2s_init();
  fake_port_tx_clear();
  r->matched = 0u;
  r->produced = 0u;
  to_connected(r, 1u);
  fake_port_tx_clear();
  r->matched = 0u;
  r->produced = 0u;
}

/* Starts an in-window phantom client call with an empty body, the way the
 * dropped request of the giveup transcripts went out. Its frames never
 * arrive, so the drop rule below consumes them. */
// covers: REL-2
static void phantom_window_call(r2s_replay_t *r, uint8_t index)
{
  uint8_t req = 0u;
  uint16_t len = 0u;
  const uint8_t *decoded;
  char label[256];

  snprintf(label, sizeof label, "%s: phantom call index %u", r->v->where, index);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, r2s_service_call(index, NULL, 0u, &req), label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(r->svc_next, req, label);
  r->svc_next++;
  stamp_frames(r);
  decoded = tx_decoded((uint16_t)(fake_port_tx_frame_count() - 1u), &len, label);
  TEST_ASSERT_TRUE_MESSAGE(len >= 7u, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(7u, decoded[0], label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x04u, decoded[2], label);
  r->drop_req_valid = 1u;
  r->drop_req_rel = decoded[3];
  r->drop_req_req = decoded[4];
  r->drop_req_idx = decoded[5];
  r->drop_req_seq = decoded[1];
}

/* Connects with the client table, completes `pre_calls` phantom calls to
 * line the req numbering up with the transcript, then re-handshakes with
 * the server table for the window. A re-handshake drops the reliable
 * streams but keeps the req numbering, which is the pre-history the
 * exchange-only transcripts assume. */
static void setup_service_window(r2s_replay_t *r, uint8_t pre_calls)
{
  r->svc_two_phase = 1u;
  use_client_table(r);
  r->now = 0u;
  fake_port_set_tick(0u);
  r2s_init();
  fake_port_tx_clear();
  r->matched = 0u;
  r->produced = 0u;
  to_connected(r, 1u);
  for (uint8_t k = 0u; k < pre_calls; k++) {
    phantom_call(r);
  }
  fake_port_tx_clear();
  r->matched = 0u;
  r->produced = 0u;
  use_server_table(r);
  to_announcing(r);
  to_connected(r, 2u);
  fake_port_tx_clear();
  r->matched = 0u;
  r->produced = 0u;
  r->now = 0u;
}

/* Connects with a fixed service table for windows without MCU calls. */
static void setup_service_static(r2s_replay_t *r, uint8_t n_services, uint8_t second_client)
{
  static const uint8_t zero[8] = {0u};

  memcpy(replay_services[0].type_hash, zero, sizeof zero);
  strcpy(replay_svc_types[0], "std_srvs/srv/Trigger");
  strcpy(replay_svc_names[0], "reset");
  replay_services[0].type_name = replay_svc_types[0];
  replay_services[0].service_name = replay_svc_names[0];
  replay_services[0].role = R2S_SVC_SERVER;
  if (second_client != 0u) {
    memcpy(replay_services[1].type_hash, zero, sizeof zero);
    strcpy(replay_svc_types[1], "std_srvs/srv/Trigger");
    strcpy(replay_svc_names[1], "trigger");
    replay_services[1].type_name = replay_svc_types[1];
    replay_services[1].service_name = replay_svc_names[1];
    replay_services[1].role = R2S_SVC_CLIENT;
  }
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK,
    r2s_services_configure_ram(replay_services, n_services), r->v->where);
  r->counts.services = n_services;
  r->now = 0u;
  fake_port_set_tick(0u);
  r2s_init();
  fake_port_tx_clear();
  r->matched = 0u;
  r->produced = 0u;
  to_connected(r, 1u);
  fake_port_tx_clear();
  r->matched = 0u;
  r->produced = 0u;
  r->now = 0u;
}

/* Replays the giveup with no MCU step: every SET is answered on the wire
 * and lost there, so the harness verifies each answer against its spec
 * bytes instead of the transcript. Heartbeats keep the link alive. */
// covers: REL-2, REL-8
static void replay_param_giveup(r2s_replay_t *r)
{
  const r2s_vec_session_t *v = r->v;

  for (uint16_t i = 0u; i < v->nsteps; i++) {
    advance_to(&r->now, v->steps[i].at_ms);
    stamp_frames(r);
    feed_host(r, i);
    while (r->matched < fake_port_tx_frame_count()) {
      uint16_t len = 0u;
      const uint8_t *decoded = tx_decoded(r->matched, &len, v->where);
      char label[256];

      snprintf(label, sizeof label, "%s step %u", v->where, i);
      if (len < 6u) {
        TEST_FAIL_MESSAGE(label);
      }
      if (decoded[0] == 4u) {
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(12u, len, label);
      } else if (decoded[0] == 6u) {
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(6u, len, label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3u, decoded[2], label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, decoded[3], label);
      } else if (decoded[0] == 3u) {
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(8u, len, label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x04u, decoded[2], label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, decoded[3], label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, decoded[4], label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0u, decoded[5], label);
      } else {
        TEST_FAIL_MESSAGE(label);
      }
      r->matched++;
    }
  }
}

/* Checks the answer the transcript leaves out: it ends right after the
 * final service QUERY, so the walk-end STATUS 1 never appears in it. The
 * walk firmware declares no service, so QUERY index 0 asks past the table
 * and the deterministic answer is STATUS 1 (SVR-7). */
// covers: SVR-7
static void check_not_connected_tail(const r2s_replay_t *r)
{
  static const uint8_t want[4] = {R2S_SVC_OP_STATUS, 0u, 0u, 1u};
  const uint8_t *decoded;
  uint16_t len = 0u;
  char label[256];

  snprintf(label, sizeof label, "%s: service walk end", r->v->where);
  TEST_ASSERT_EQUAL_UINT16_MESSAGE((uint16_t)(r->matched + 1u),
    fake_port_tx_frame_count(), label);
  decoded = tx_decoded(r->matched, &len, r->v->where);
  TEST_ASSERT_EQUAL_UINT16_MESSAGE((uint16_t)(sizeof want + 4u), len, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(7u, decoded[0], label);
  TEST_ASSERT_EQUAL_MEMORY_MESSAGE(want, decoded + 2u, sizeof want, label);
}

/* Dispatches one transcript to its replay. Walk transcripts boot the
 * firmware the DECLAREs describe; exchange-only ones synthesize the
 * handshake and the pre-history their counters assume. The giveup with no
 * MCU step and the reliable SET replay mark their lost host frame, which
 * never reaches the session, and so does the after_giveup tail whose ack
 * the transcript loses on the wire. */
void r2s_vec_check_session(const r2s_vec_session_t *v)
{
  r2s_replay_t r;

  memset(&r, 0, sizeof r);
  r.v = v;
  r.drop_param_rel = 0xFFu;
  r.drop_result_rel = 0xFFu;
  r.pending_hello = 0xFFFFu;
  r.loose_step = 0xFFFFu;
  r.exact_seq = 1u;
  if (strcmp(v->name, "param_walk_retry") == 0) {
    r.lost_host[0] = 4u;
    r.n_lost_host = 1u;
    setup_walk(&r);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "param_set_reliable") == 0) {
    r.exact_seq = 0u;
    r.lost_host[0] = 0u;
    r.n_lost_host = 1u;
    setup_param_session(&r);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "param_set_giveup") == 0) {
    setup_param_session(&r);
    replay_param_giveup(&r);
  } else if (strcmp(v->name, "param_set_after_giveup") == 0) {
    r.exact_seq = 0u;
    r.drop_param_rel = 1u;
    r.lost_host[0] = 12u;
    r.n_lost_host = 1u;
    setup_param_session(&r);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "service_call") == 0) {
    setup_service_window(&r, 1u);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "service_after_giveup") == 0) {
    r.exact_seq = 0u;
    /* REQUEST rel 2 goes out once and is compared; its retries fall away
     * unacked, and the acks of this step and of the req 7 call never
     * arrive either. */
    r.drop_req_valid = 1u;
    r.drop_req_rel = 2u;
    r.drop_req_req = 6u;
    r.drop_req_idx = 0u;
    r.drop_req_seq = 2u;
    r.lost_host[0] = 9u;
    r.lost_host[1] = 16u;
    r.n_lost_host = 2u;
    setup_service_window(&r, 5u);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "service_not_connected") == 0) {
    r.tail_extra = 1u;
    setup_walk(&r);
    replay_window(&r, 0u);
    check_not_connected_tail(&r);
  } else if (strcmp(v->name, "service_request_busy") == 0) {
    setup_service_static(&r, 1u, 0u);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "service_response_busy") == 0) {
    setup_service_static(&r, 2u, 1u);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "param_rehandshake") == 0) {
    /* Step 11 carries the frame seq the walk had before the handshake rule
     * restarts it, so its payload checks without its seq. */
    r.loose_step = 11u;
    setup_walk(&r);
    replay_window(&r, 0u);
  } else if (strcmp(v->name, "action_after_giveup") == 0) {
    r.exact_seq = 0u;
    r.drop_result_rel = 1u;
    r.auto_result = 1u;
    /* The ack of the busy GOAL_RESP never arrives, so the MCU repeats it
     * once before the duplicate is acked. */
    r.lost_host[0] = 18u;
    r.n_lost_host = 1u;
    setup_walk(&r);
    replay_window(&r, 0u);
  } else {
    setup_walk(&r);
    replay_window(&r, 0u);
  }
}

/* Compares one captured frame against one transcript step's bytes. With
 * exact_seq the encoded bytes must match; without it the frame seq rides
 * the transcript's untold pre-history, so the check decodes the capture
 * and compares only the topic and the payload, which still pins the REL
 * stream. */
static void assert_frame_equal(
  const r2s_replay_t *r, const uint8_t *frame, uint16_t frame_len,
  const r2s_vec_session_step_t *step, uint16_t index, uint8_t exact)
{
  static uint8_t want[WIRE_MAX];
  char label[256];
  char hex[R2S_HEX_TEXT_MAX];
  uint16_t want_len;

  TEST_ASSERT_TRUE_MESSAGE(step->frame_len <= (uint16_t)R2S_MAX_FRAME, r->v->where);
  want_len = r2s_test_frame(want, step->frame[0], step->frame[1], step->frame + 2u,
      (uint16_t)(step->frame_len - 4u));
  want_len--;
  if (exact != 0u) {
    if (frame == NULL || frame_len != want_len || memcmp(frame, want, want_len) != 0) {
      r2s_hex_format(want, want_len > 64u ? 64u : want_len, hex, sizeof hex);
      printf("%s step %u at %ums: want MCU frame %s\n", r->v->where, index, step->at_ms, hex);
      if (frame != NULL) {
        r2s_hex_format(frame, frame_len > 64u ? 64u : frame_len, hex, sizeof hex);
        printf("%s step %u: got MCU frame %s\n", r->v->where, index, hex);
      } else {
        printf("%s step %u: the session sent nothing more\n", r->v->where, index);
      }
      snprintf(label, sizeof label, "%s step %u at %ums: MCU frame differs", r->v->where,
        index, step->at_ms);
      TEST_FAIL_MESSAGE(label);
    }
    return;
  }
  {
    uint16_t decoded_len = 0u;
    const uint8_t *decoded = (frame == NULL) ? NULL :
      tx_decoded(r->matched, &decoded_len, r->v->where);
    uint16_t payload_len = (uint16_t)(step->frame_len - 4u);

    if (decoded == NULL || decoded_len != step->frame_len ||
      decoded[0] != step->frame[0] ||
      memcmp(decoded + 2u, step->frame + 2u, payload_len) != 0)
    {
      r2s_hex_format(step->frame, step->frame_len, hex, sizeof hex);
      printf("%s step %u at %ums: want MCU payload %s\n", r->v->where, index, step->at_ms,
        hex);
      if (decoded != NULL) {
        r2s_hex_format(decoded, decoded_len > 64u ? 64u : decoded_len, hex, sizeof hex);
        printf("%s step %u: got MCU payload %s\n", r->v->where, index, hex);
      } else {
        printf("%s step %u: the session sent nothing more\n", r->v->where, index);
      }
      snprintf(label, sizeof label, "%s step %u at %ums: MCU payload differs", r->v->where,
        index, step->at_ms);
      TEST_FAIL_MESSAGE(label);
    }
  }
}

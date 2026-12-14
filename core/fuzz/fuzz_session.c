// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Fuzz target: the MCU session on arbitrary bytes from the host. The input
 * is the RX stream; the tick advances with every port call so heartbeats,
 * retransmits and the link timeout fire without an endless loop. The session
 * must take any input without crashing, hanging or touching memory out of
 * bounds; the sanitizers are the oracle. User-topic frames decode through
 * the fuzz table, so the run reaches the codec through the session too. The
 * harness announces parameters of every scalar type, one server service,
 * one client service and one action, so host frames reach those parsers
 * instead of the unknown-channel drop. It only drives the session API and
 * seeds from spec vectors, with no HELLO byte layout of its own. Bit 0 of
 * the first byte runs the framed-records mode: the input is rCOBS units,
 * each decoded with its CRC recomputed and re-encoded, so mutations reach
 * past the framer instead of dying in it; without it the input is the raw
 * stream. Bit 1 prepends a synthetic READY: the functional seeds assume a
 * connected session, so half the corpus skips the walk and exercises the
 * connected parsers instead. A control byte per spin round drives the
 * application side (take request, send response, service call, action
 * result and feedback) from the same input, so those paths run under every
 * seed too. */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "r2s/r2s.h"
#include "r2s/r2s_actions.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_crc.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_params.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_rcobs.h"
#include "r2s/r2s_services.h"
#include "r2s/r2s_session.h"

#include "fuzz_codec_table.h"

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);
size_t LLVMFuzzerCustomMutator(uint8_t *data, size_t size, size_t max_size, unsigned int seed);

/* The input as the host's byte stream, read front to back. */
static const uint8_t *feed;
static size_t feed_len;
static size_t feed_pos;
static uint32_t tick;

uint16_t r2s_port_read(uint8_t *buf, uint16_t max)
{
  size_t left = feed_len - feed_pos;
  size_t n = left < max ? left : max;

  tick += 64u;
  if (n > 0u) {
    memcpy(buf, feed + feed_pos, n);
    feed_pos += n;
  }
  return (uint16_t)n;
}

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  (void)buf;
  (void)len;
}

uint16_t r2s_port_tx_free(void)
{
  return 0xFFFFu;
}

uint32_t r2s_port_tick(void)
{
  tick += 64u;
  return tick;
}

/* The shared flags set R2S_MAX_LINKS above 1, so the framer reaches the
 * port through these instead: the harness drives one link, so any other
 * id aborts instead of feeding a second stream. */
uint16_t r2s_port_read_link(uint8_t link, uint8_t *buf, uint16_t max)
{
  if (link != 0u) {
    abort();
  }
  return r2s_port_read(buf, max);
}

uint32_t r2s_port_tick_link(uint8_t link)
{
  if (link != 0u) {
    abort();
  }
  return r2s_port_tick();
}

void r2s_codec_dispatch(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  static fuzz_msg_union_t msg;
  uint16_t type = (uint16_t)((topic_id + seq) % FUZZ_CODEC_TYPE_COUNT);
  uint8_t field = 0u;

  (void)r2s_codec_decode(&FUZZ_CODEC_TABLE, type, payload, len, (uint8_t)(seq & 1u), &msg, &field);
}

/* The framed mode bounds: the rCOBS API counts in uint16_t, so longer
 * inputs run truncated, and one extra code byte per unit bounds the
 * re-encoded output below twice the input. */
#define FUZZ_WIRE_MAX 65535u
#define FUZZ_WIRE_OUT_MAX (2u * FUZZ_WIRE_MAX + 2u)

static uint8_t framed_wire[FUZZ_WIRE_OUT_MAX];
static uint8_t unit_buf[FUZZ_WIRE_MAX + 1u];

/* Repairs one wire unit: decodes it, recomputes the CRC over the frame and
 * re-encodes it. A valid unit comes back byte-identical; a mutated one
 * stays parseable past the framer. Returns the bytes written, or 0 when
 * the unit is undecodable or nothing fits anymore. */
static size_t repair_unit(const uint8_t *unit, size_t len, uint8_t *out, size_t cap)
{
  uint8_t *decoded = NULL;
  uint16_t decoded_len = 0u;
  uint16_t crc;
  r2s_rcobs_encoder_t enc;
  size_t at = 0u;
  uint16_t i;

  if (len == 0u || len > FUZZ_WIRE_MAX) {
    return 0u;
  }
  memcpy(unit_buf, unit, len);
  if (r2s_rcobs_decode(unit_buf, (uint16_t)len, &decoded, &decoded_len) != R2S_RCOBS_OK) {
    return 0u;
  }
  if (decoded_len < 4u) {
    return 0u;
  }
  crc = r2s_crc16_update_buf(R2S_CRC16_INIT, decoded, (uint16_t)(decoded_len - 2u));
  decoded[decoded_len - 2u] = (uint8_t)(crc & 0xFFu);
  decoded[decoded_len - 1u] = (uint8_t)(crc >> 8);
  r2s_rcobs_encoder_init(&enc);
  for (i = 0u; i < decoded_len; i++) {
    uint8_t tmp[R2S_RCOBS_MAX_EMIT];
    uint8_t n = r2s_rcobs_encode_byte(&enc, decoded[i], tmp);
    uint8_t k;

    if (at + n + 2u > cap) {
      return 0u;
    }
    for (k = 0u; k < n; k++) {
      out[at++] = tmp[k];
    }
  }
  {
    uint8_t tmp[R2S_RCOBS_MAX_EMIT];
    uint8_t n = r2s_rcobs_encode_end(&enc, tmp);

    if (at + (size_t)n + 1u > cap) {
      return 0u;
    }
    memcpy(out + at, tmp, n);
    at += n;
    out[at++] = 0x00u;
  }
  return at;
}

/* Runs the framed-records mode over the input: every delimited unit is
 * repaired and the repaired units are the stream. Units the decoder
 * refuses pass through untouched, so the framer still meets them. */
static size_t append_framed_wire(const uint8_t *data, size_t size, size_t at)
{
  size_t start = 0u;
  size_t i;

  for (i = 0u; i <= size; i++) {
    if (i == size || data[i] == 0x00u) {
      size_t span = i - start;
      size_t wrote;

      if (span > 0u) {
        wrote = repair_unit(data + start, span, framed_wire + at, sizeof framed_wire - at);
        if (wrote > 0u) {
          at += wrote;
        } else if (at + span + 1u <= sizeof framed_wire) {
          memcpy(framed_wire + at, data + start, span);
          at += span;
          framed_wire[at++] = 0x00u;
        } else {
          break;
        }
      }
      start = i + 1u;
    }
  }
  return at;
}

/* One synthetic READY with a nonzero token: the session connects on it
 * without any walk, so the functional seeds meet the connected parsers. */
static size_t append_ready(size_t at)
{
  static const uint8_t token[4] = {0x78u, 0x56u, 0x34u, 0x12u};
  uint8_t frame[9];
  uint16_t crc;
  r2s_rcobs_encoder_t enc;
  uint16_t i;

  frame[0] = 0x00u;
  frame[1] = 0x00u;
  frame[2] = 0x06u;
  memcpy(frame + 3u, token, sizeof token);
  crc = r2s_crc16_update_buf(R2S_CRC16_INIT, frame, 7u);
  frame[7] = (uint8_t)(crc & 0xFFu);
  frame[8] = (uint8_t)(crc >> 8);
  r2s_rcobs_encoder_init(&enc);
  for (i = 0u; i < sizeof frame; i++) {
    uint8_t tmp[R2S_RCOBS_MAX_EMIT];
    uint8_t n = r2s_rcobs_encode_byte(&enc, frame[i], tmp);
    uint8_t k;

    if (at + (size_t)n + 2u > sizeof framed_wire) {
      return at;
    }
    for (k = 0u; k < n; k++) {
      framed_wire[at++] = tmp[k];
    }
  }
  {
    uint8_t tmp[R2S_RCOBS_MAX_EMIT];
    uint8_t n = r2s_rcobs_encode_end(&enc, tmp);

    if (at + (size_t)n + 1u > sizeof framed_wire) {
      return at;
    }
    memcpy(framed_wire + at, tmp, n);
    at += n;
    framed_wire[at++] = 0x00u;
  }
  return at;
}

#ifdef R2S_WITH_SERVICES
static void drive_service(uint8_t op, uint8_t arg)
{
  static uint8_t req_payload[64];
  uint8_t index = 0u;
  uint8_t req_id = 0u;
  uint16_t len = 0u;
  uint8_t call_id = 0u;
  uint8_t status = 0u;

  switch (op & 7u) {
    case 1u:
      if (r2s_service_take_request(&index, &req_id, req_payload, sizeof req_payload, &len) ==
        R2S_OK)
      {
        (void)r2s_service_send_response(req_id, R2S_SVC_OK, NULL, 0u);
      }
      break;
    case 2u:
      if (r2s_service_take_request(&index, &req_id, req_payload, sizeof req_payload, &len) ==
        R2S_OK)
      {
        uint16_t echo = len > sizeof req_payload ? (uint16_t)sizeof req_payload : len;

        (void)r2s_service_send_response(req_id, (uint8_t)(arg & 3u), req_payload, echo);
      }
      break;
    case 3u:
      (void)r2s_service_call(1u, NULL, 0u, &call_id);
      break;
    default:
      (void)r2s_service_take_response(&req_id, &status, req_payload, sizeof req_payload, &len);
      break;
  }
}
#endif

#ifdef R2S_WITH_ACTIONS
static void drive_action(uint8_t op, uint8_t arg)
{
  static const uint8_t outcomes[] = {R2S_ACT_SUCCEEDED, R2S_ACT_CANCELED, R2S_ACT_ABORTED};
  uint8_t state = r2s_actions_state(0u);
  uint8_t goal = r2s_actions_goal_seq(0u);

  switch (op & 7u) {
    case 5u:
      if (state == R2S_ACT_EXECUTING || state == R2S_ACT_CANCELING) {
        (void)r2s_actions_feedback(0u, goal, NULL, 0u);
      }
      break;
    case 6u:
      if (state == R2S_ACT_EXECUTING || state == R2S_ACT_CANCELING) {
        (void)r2s_actions_result(0u, goal, outcomes[arg % 3u], NULL, 0u);
      }
      break;
    case 7u:
      if ((arg & 1u) != 0u) {
        (void)r2s_actions_answer_goal(0u, goal, (uint8_t)(((unsigned int)arg >> 1) & 3u));
      } else {
        (void)r2s_actions_answer_cancel(0u, goal, (uint8_t)(((unsigned int)arg >> 1) % 3u));
      }
      break;
    default:
      break;
  }
}
#endif

/* One control byte per spin round, sampled across the input: the low bits
 * pick the application call, the high bits feed it, so the stream mutates
 * with the wire. Refusals are ordinary returns the harness ignores; the
 * sanitizers stay the oracle. */
static void drive_app(const uint8_t *data, size_t size, uint32_t round)
{
#ifdef R2S_WITH_SERVICES
  uint8_t op = 0u;
  uint8_t arg = 0u;
#endif
#ifdef R2S_WITH_ACTIONS
  uint8_t act = 0u;
  uint8_t act_arg = 0u;
#endif

  if (size == 0u) {
    return;
  }
#ifdef R2S_WITH_SERVICES
  op = data[round % size];
  arg = data[(round + size / 2u) % size];
  drive_service(op, arg);
#endif
#ifdef R2S_WITH_ACTIONS
  act = data[(round + size / 4u) % size];
  act_arg = data[(round + 3u * size / 4u) % size];
  drive_action(act, act_arg);
#endif
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
  static const r2s_topic_t topics[] = {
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
  /* The announced parameters, services and action: every scalar param
   * type so the walks declare each encoding, and one of each service role
   * and the action, so the seeds walk real tables. */
  static r2s_param_t params[] = {
    {"led", R2S_PARAM_BOOL, 0u, 0u, {.b = 1u}, {.b = 0u}},
    {"gain", R2S_PARAM_I64, 0u, 0u, {.i = -3}, {.i = 0}},
    {"rate", R2S_PARAM_F64, 0u, 0u, {.f = 0.5}, {.f = 0.0}},
  };
  static r2s_service_t services[] = {
    {"std_srvs/srv/Trigger",
      "reset",
      R2S_SVC_SERVER,
      {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x08u}},
    {"std_srvs/srv/Trigger",
      "trigger",
      R2S_SVC_CLIENT,
      {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}},
  };
  static const r2s_action_t actions[] = {
    {{0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u},
      "test_msgs/action/Fibonacci",
      "spin"},
  };
  int framed = size > 0u && (data[0] & 1u) != 0u;
  int connected = size > 0u && (data[0] & 2u) != 0u;
  uint32_t rounds;

  if (connected || framed) {
    size_t at = 0u;
    size_t capped = size > FUZZ_WIRE_MAX ? FUZZ_WIRE_MAX : size;

    if (connected) {
      at = append_ready(at);
    }
    if (framed) {
      at = append_framed_wire(data, capped, at);
    } else if (at + capped <= sizeof framed_wire) {
      memcpy(framed_wire + at, data, capped);
      at += capped;
    }
    feed = framed_wire;
    feed_len = at;
    feed_pos = 0u;
  } else {
    feed = data;
    feed_len = size;
    feed_pos = 0u;
  }
  tick = 0u;
  r2s_framer_init();
  if (r2s_session_configure("node", topics, 2u) != R2S_OK) {
    abort();
  }
  if (r2s_params_configure(params, 3) != R2S_OK) {
    abort();
  }
  if (r2s_services_configure(services, 2) != R2S_OK) {
    abort();
  }
  if (r2s_actions_configure(actions, 1) != R2S_OK) {
    abort();
  }
  r2s_init();
  for (rounds = 0u; rounds < 16u && (feed_pos < feed_len || rounds < 8u); rounds++) {
    drive_app(data, size, rounds);
    r2s_spin_some();
  }
  return 0;
}

/* A small linear generator from libFuzzer's seed, so the custom mutator is
 * deterministic without carrying its own state. */
static unsigned int fuzz_rand(unsigned int *seed)
{
  *seed = *seed * 1103515245u + 12345u;
  return (*seed >> 16) & 0x7FFFu;
}

/* Raw-mode byte mutations, the default scheme's small moves by hand: flip,
 * insert, erase or swap. The framed path below keeps the records valid
 * instead, so this only runs on the raw half of the corpus. */
static size_t mutate_raw(uint8_t *data, size_t size, size_t max_size, unsigned int *seed)
{
  unsigned int pick = fuzz_rand(seed) % 4u;
  size_t at = size == 0u ? 0u : (size_t)(fuzz_rand(seed) % (unsigned int)size);

  switch (pick) {
    case 0u:
      if (size == 0u) {
        return 0u;
      }
      data[at] ^= (uint8_t)(1u << (fuzz_rand(seed) % 8u));
      return size;
    case 1u:
      if (size >= max_size) {
        return size;
      }
      memmove(data + at + 1u, data + at, size - at);
      data[at] = (uint8_t)fuzz_rand(seed);
      return size + 1u;
    case 2u:
      if (size == 0u) {
        return 0u;
      }
      memmove(data + at, data + at + 1u, size - at - 1u);
      return size - 1u;
    default:
      if (size < 2u) {
        return size;
      }
      at = (size_t)(fuzz_rand(seed) % (unsigned int)(size - 1u));
      {
        uint8_t tmp = data[at];

        data[at] = data[at + 1u];
        data[at + 1u] = tmp;
      }
      return size;
  }
}

/* One repaired unit's span in the scratch copy: the unit plus its
 * delimiter, or nothing when the repair or the room runs out. */
static size_t emit_repaired(const uint8_t *unit, size_t len, uint8_t *out, size_t cap)
{
  size_t wrote = repair_unit(unit, len, out, cap);

  if (wrote > 0u) {
    return wrote;
  }
  if (len + 1u > cap) {
    return 0u;
  }
  memcpy(out, unit, len);
  out[len] = 0x00u;
  return len + 1u;
}

static uint8_t mutate_scratch[FUZZ_WIRE_OUT_MAX];
static uint8_t mutate_unit[FUZZ_WIRE_MAX + 1u];

/* How many output bytes one more unit may take: the scratch left and the
 * caller's cap meet here, so the stream stays whole and within max_size. */
static size_t emit_room(size_t at, size_t max_size)
{
  size_t room;

  if (at >= max_size) {
    return 0u;
  }
  room = sizeof mutate_scratch - at;

  if (max_size - at < room) {
    room = max_size - at;
  }
  return room;
}

/* Framed-mode structural mutations: the units are decoded, one is mutated
 * or moved, and every touched unit is repaired, so the output stays a
 * valid record stream the session parses instead of the framer dropping. */
static size_t mutate_framed(uint8_t *data, size_t size, size_t max_size, unsigned int seed)
{
  static size_t starts[FUZZ_WIRE_MAX + 1u];
  static size_t lens[FUZZ_WIRE_MAX + 1u];
  size_t count = 0u;
  size_t start = 0u;
  size_t i;
  size_t at = 0u;
  unsigned int pick;
  size_t victim;

  if (size > FUZZ_WIRE_MAX) {
    size = FUZZ_WIRE_MAX;
  }
  if (max_size > sizeof mutate_scratch) {
    max_size = sizeof mutate_scratch;
  }
  for (i = 0u; i <= size; i++) {
    if (i == size || data[i] == 0x00u) {
      if (i > start && count <= FUZZ_WIRE_MAX) {
        starts[count] = start;
        lens[count] = i - start;
        count++;
      }
      start = i + 1u;
    }
  }
  if (count == 0u || max_size == 0u) {
    return size;
  }
  pick = fuzz_rand(&seed) % 5u;
  victim = (size_t)(fuzz_rand(&seed) % (unsigned int)count);
  for (i = 0u; i < count; i++) {
    const uint8_t *unit = data + starts[i];
    size_t len = lens[i];
    const uint8_t *emit = unit;

    if (i == victim && (pick == 0u || pick == 1u)) {
      memcpy(mutate_unit, unit, len);
      if (pick == 0u) {
        mutate_unit[(size_t)(fuzz_rand(&seed) % (unsigned int)len)] ^=
          (uint8_t)(1u << (fuzz_rand(&seed) % 8u));
      } else if (len > 0u) {
        size_t drop = (size_t)(fuzz_rand(&seed) % (unsigned int)len);

        memmove(mutate_unit + drop, mutate_unit + drop + 1u, len - drop - 1u);
        len--;
      }
      emit = mutate_unit;
    }
    if (i == victim && pick == 2u) {
      continue;
    }
    at += emit_repaired(emit, len, mutate_scratch + at, emit_room(at, max_size));
    if (at >= max_size) {
      break;
    }
    if (i == victim && pick == 3u) {
      at += emit_repaired(emit, len, mutate_scratch + at, emit_room(at, max_size));
    }
    if (i == victim && pick == 4u && count > 1u) {
      size_t other = (victim + 1u) % count;

      at += emit_repaired(
        data + starts[other], lens[other], mutate_scratch + at, emit_room(at, max_size));
    }
    if (at >= max_size) {
      break;
    }
  }
  if (at == 0u || at > max_size) {
    return size;
  }
  memcpy(data, mutate_scratch, at);
  return at;
}

size_t LLVMFuzzerCustomMutator(uint8_t *data, size_t size, size_t max_size, unsigned int seed)
{
  int framed = size > 0u && (data[0] & 1u) != 0u;

  if (size == 0u) {
    if (max_size == 0u) {
      return 0u;
    }
    data[0] = (uint8_t)(seed & 0xFFu);
    return 1u;
  }
  if ((seed & 15u) == 0u) {
    data[0] ^= (uint8_t)(1u << ((seed >> 4) & 1u));
    return size;
  }
  if (framed) {
    return mutate_framed(data, size, max_size, seed);
  }
  return mutate_raw(data, size, max_size, &seed);
}

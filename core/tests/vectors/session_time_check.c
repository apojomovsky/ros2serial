// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Conformance: the time_sync transcript through the MCU session, against
 * a time-only 1 MHz build. Its sizes and feature bit match the build, so
 * the HELLO replays byte for byte. A PING goes out when its delimiter
 * would have arrived: the transcript pins that tick in the matching PONG,
 * so the harness delivers each PING at its PONG's tick instead of its send
 * time. The last PING has no recorded PONG, so its answer is shape-checked
 * only. Heartbeats fall where the link puts them and carry no pinned
 * counters, so the harness checks their shape and consumes them. */

// covers: TIM-1, TIM-2
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_rcobs.h"
#include "r2s/r2s_session.h"
#include "unity.h"
#include "vectors.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

static uint32_t s_now;
static uint16_t s_matched;
static uint16_t s_produced;
static uint32_t s_prod_ms[1024];

/* Decodes one captured TX frame for classification. */
static const uint8_t * tx_decoded(
  uint16_t index, uint16_t *len,
  const char *where)
{
  static uint8_t scratch[WIRE_MAX];
  uint16_t raw_len = 0u;
  const uint8_t *raw = fake_port_tx_frame(index, &raw_len);
  uint8_t *decoded = NULL;
  uint16_t decoded_len = 0u;

  TEST_ASSERT_NOT_NULL_MESSAGE(raw, where);
  TEST_ASSERT_TRUE_MESSAGE(raw_len <= (uint16_t)sizeof scratch, where);
  memcpy(scratch, raw, raw_len);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(
      R2S_RCOBS_OK, r2s_rcobs_decode(scratch, raw_len, &decoded, &decoded_len),
      where);
  *len = decoded_len;
  return decoded;
}

static void stamp_frames(void)
{
  TEST_ASSERT_TRUE_MESSAGE(fake_port_tx_frame_count() < 1024u, "time_sync");
  while (s_produced < fake_port_tx_frame_count()) {
    s_prod_ms[s_produced] = s_now;
    s_produced++;
  }
}

static void advance_to(uint32_t at_ms)
{
  while (s_now < at_ms) {
    fake_port_advance((uint32_t)(R2S_TICK_HZ / 1000u));
    s_now++;
    r2s_spin_some();
  }
  stamp_frames();
}

static void feed_wire(
  const uint8_t *decoded, uint16_t decoded_len,
  const char *where)
{
  static uint8_t wire[WIRE_MAX];
  char label[256];
  uint16_t wire_len;

  snprintf(label, sizeof label, "%s: host frame", where);
  TEST_ASSERT_TRUE_MESSAGE(decoded_len >= 4u, label);
  wire_len = r2s_test_frame(wire, decoded[0], decoded[1], decoded + 2u,
      (uint16_t)(decoded_len - 4u));
  for (uint16_t i = 0u; i < wire_len; i++) {
    fake_port_queue_rx(wire + i, 1u);
    r2s_spin_some();
  }
  stamp_frames();
}

/* Compares one MCU frame against one transcript step's bytes. */
static void assert_frame_equal(
  const r2s_vec_session_t *v, uint16_t index,
  const uint8_t *frame, uint16_t frame_len)
{
  static uint8_t want[WIRE_MAX];
  const r2s_vec_session_step_t *step = &v->steps[index];
  uint16_t want_len;

  TEST_ASSERT_TRUE_MESSAGE(step->frame_len <= (uint16_t)R2S_MAX_FRAME,
                           v->where);
  want_len = r2s_test_frame(want, step->frame[0], step->frame[1],
                            step->frame + 2u, (uint16_t)(step->frame_len - 4u));
  want_len--;
  if (frame == NULL || frame_len != want_len ||
    memcmp(frame, want, want_len) != 0)
  {
    char label[256];
    char hex[R2S_HEX_TEXT_MAX];

    r2s_hex_format(want, want_len > 64u ? 64u : want_len, hex, sizeof hex);
    printf("%s step %u at %ums: want MCU frame %s\n", v->where, index,
           step->at_ms, hex);
    if (frame != NULL) {
      r2s_hex_format(frame, frame_len > 64u ? 64u : frame_len, hex, sizeof hex);
      printf("%s step %u: got MCU frame %s\n", v->where, index, hex);
    } else {
      printf("%s step %u: the session sent nothing more\n", v->where, index);
    }
    snprintf(label, sizeof label, "%s step %u at %ums: MCU frame differs",
             v->where, index, step->at_ms);
    TEST_FAIL_MESSAGE(label);
  }
}

/* Delivers one PING at the tick its PONG records, then compares the PONG.
 * The transcript's send time is when the host sent it; the tick is when
 * its delimiter arrived, 2 ms later on this link. */
// covers: TIM-1, TIM-2
static void replay_ping(
  const r2s_vec_session_t *v, uint16_t ping,
  uint16_t pong)
{
  const r2s_vec_session_step_t *ping_step = &v->steps[ping];
  const r2s_vec_session_step_t *pong_step = &v->steps[pong];
  const uint8_t *frame;
  uint16_t frame_len = 0u;
  uint32_t tick;
  char label[256];

  snprintf(label, sizeof label, "%s step %u", v->where, ping);
  TEST_ASSERT_TRUE_MESSAGE(pong_step->frame_len >= 10u, label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, pong_step->frame[0], label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x02u, pong_step->frame[2], label);
  TEST_ASSERT_EQUAL_UINT8_MESSAGE(ping_step->frame[3], pong_step->frame[3],
                                  label);
  tick = (uint32_t)pong_step->frame[4] | ((uint32_t)pong_step->frame[5] << 8u) |
    ((uint32_t)pong_step->frame[6] << 16u) |
    ((uint32_t)pong_step->frame[7] << 24u);
  advance_to(ping_step->at_ms);
  fake_port_set_tick(tick);
  s_now = tick / (uint32_t)(R2S_TICK_HZ / 1000u);
  feed_wire(ping_step->frame, ping_step->frame_len, v->where);
  advance_to(pong_step->at_ms);
  frame = fake_port_tx_frame(s_matched, &frame_len);
  assert_frame_equal(v, pong, frame, frame_len);
  s_matched++;
  if (s_prod_ms[s_matched - 1u] > pong_step->at_ms) {
    snprintf(label, sizeof label, "%s step %u at %ums: PONG came out at %ums",
             v->where, pong, pong_step->at_ms, s_prod_ms[s_matched - 1u]);
    TEST_FAIL_MESSAGE(label);
  }
}

void r2s_vec_check_session(const r2s_vec_session_t *v)
{
  uint8_t done[64];

  TEST_ASSERT_EQUAL_STRING_MESSAGE("time_sync", v->name, v->where);
  TEST_ASSERT_TRUE_MESSAGE(v->nsteps < 64u, v->where);
  memset(done, 0, sizeof done);
  TEST_ASSERT_EQUAL_UINT32_MESSAGE(2300u, v->steps[0].at_ms, v->where);
  r2s_session_configure_ram("node", NULL, 0u);
  s_now = v->steps[0].at_ms;
  fake_port_set_tick(s_now * (uint32_t)(R2S_TICK_HZ / 1000u));
  r2s_init();
  stamp_frames();
  for (uint16_t i = 0u; i < v->nsteps; i++) {
    const r2s_vec_session_step_t *step = &v->steps[i];
    uint16_t frame_len = 0u;
    const uint8_t *frame;

    if (done[i] != 0u) {
      continue;
    }
    if (step->at_ms < s_now) {
      continue;
    }
    if (step->from_host != 0u && step->frame[0] == 1u && step->frame_len > 4u &&
      step->frame[2] == 0x01u)
    {
      /* A PING: answer it at its PONG's tick, or plainly when the
       * transcript records no PONG for it. */
      uint16_t pong = 0xFFFFu;

      for (uint16_t k = (uint16_t)(i + 1u); k < v->nsteps; k++) {
        if (done[k] == 0u && v->steps[k].from_host == 0u &&
          v->steps[k].frame[0] == 1u && v->steps[k].frame_len > 4u &&
          v->steps[k].frame[2] == 0x02u &&
          v->steps[k].frame[3] == step->frame[3])
        {
          pong = k;
          break;
        }
      }
      if (pong != 0xFFFFu) {
        replay_ping(v, i, pong);
        done[pong] = 1u;
        continue;
      }
      advance_to(step->at_ms);
      feed_wire(step->frame, step->frame_len, v->where);
      for (;; ) {
        uint16_t len = 0u;
        const uint8_t *peek = tx_decoded(s_matched, &len, v->where);

        if (len != 12u || peek[0] != 4u) {
          break;
        }
        s_matched++;
      }
      frame = fake_port_tx_frame(s_matched, &frame_len);
      {
        uint16_t len = 0u;
        const uint8_t *decoded = tx_decoded(s_matched, &len, v->where);
        char label[256];

        snprintf(label, sizeof label, "%s step %u: unrecorded PONG", v->where,
                 i);
        TEST_ASSERT_NOT_NULL_MESSAGE(frame, label);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(10u, len, label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(1u, decoded[0], label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0x02u, decoded[2], label);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(step->frame[3], decoded[3], label);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(
            s_now * (uint32_t)(R2S_TICK_HZ / 1000u),
          (uint32_t)decoded[4] | ((uint32_t)decoded[5] << 8u) |
          ((uint32_t)decoded[6] << 16u) | ((uint32_t)decoded[7] << 24u),
            label);
      }
      s_matched++;
      continue;
    }
    advance_to(step->at_ms);
    if (step->from_host != 0u) {
      feed_wire(step->frame, step->frame_len, v->where);
      continue;
    }
    frame = fake_port_tx_frame(s_matched, &frame_len);
    if (frame != NULL) {
      uint16_t len = 0u;
      const uint8_t *decoded = tx_decoded(s_matched, &len, v->where);

      if (len == 12u && decoded[0] == 4u) {
        s_matched++;
        continue;
      }
    }
    assert_frame_equal(v, i, frame, frame_len);
    s_matched++;
    if (s_prod_ms[s_matched - 1u] > step->at_ms) {
      char label[256];

      snprintf(label, sizeof label,
               "%s step %u at %ums: MCU frame came out at %ums", v->where, i,
               step->at_ms, s_prod_ms[s_matched - 1u]);
      TEST_FAIL_MESSAGE(label);
    }
  }
  while (s_matched < fake_port_tx_frame_count()) {
    uint16_t len = 0u;
    const uint8_t *decoded = tx_decoded(s_matched, &len, v->where);
    char label[256];

    snprintf(label, sizeof label, "%s: extra MCU frame", v->where);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(12u, len, label);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(4u, decoded[0], label);
    s_matched++;
  }
}

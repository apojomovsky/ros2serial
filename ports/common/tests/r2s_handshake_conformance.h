// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The shared handshake conformance: every port's host test links this and
 * implements the five hooks below for its fakes. The run boots the core
 * through the port, checks the boot HELLO on the fake TX, crosses the
 * timer wrap, feeds READY on the fake RX, and checks CONNECTED with a
 * heartbeat. Covers SES-1, SES-5, SES-6, SES-9, SES-10 and FRM-14. */
#ifndef R2S_HANDSHAKE_CONFORMANCE_H
#define R2S_HANDSHAKE_CONFORMANCE_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "r2s/r2s.h"
#include "r2s/r2s_crc.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_rcobs.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"

/// Resets the fakes and starts the port hardware, as the contract test does.
void r2s_conformance_hw_reset(void);

/// Makes one received byte available to the next r2s_port_read().
void r2s_conformance_rx_push(uint8_t byte);

/// Copies the captured TX bytes since the last call into out, up to max.
/**
 * \param[out] out where to copy the captured bytes.
 * \param[in] max how many bytes out holds.
 * \return How many bytes it copied.
 */
uint16_t r2s_conformance_tx_drain(uint8_t *out, uint16_t max);

/// Advances the fake timer by ms milliseconds.
void r2s_conformance_tick_advance(uint32_t ms);

/// Parks the fake timer just below a wrap, before the run boots.
/* The advance after boot then crosses it: the 2^32 tick wrap on a
 * millisecond timer, several hardware wraps on a scaled one. */
void r2s_conformance_tick_near_wrap(void);

#define R2S_CONFORMANCE_CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("fail line %d: %s\n", __LINE__, #cond); \
      return 1; \
    } \
  } while (0)

/* The node the run announces: four letters, no topics. */
static const char r2s_conformance_node[] = "demo";

/* The READY payload the run feeds: op 0x06 with token 1. */
static const uint8_t r2s_conformance_ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

/* The largest decoded frame the encoder below takes: topic, seq, the
 * READY payload and its CRC. Sized from those parts, so a longer payload
 * a future step feeds fails its length check instead of overflowing. */
#define R2S_CONFORMANCE_RAW_CAP \
  (R2S_TX_OVERHEAD + (uint16_t)sizeof(r2s_conformance_ready))

/* Encodes one host frame, delimiter included, into out. */
static uint16_t r2s_conformance_encode(
  uint8_t *out, uint8_t topic, uint8_t seq, const uint8_t *payload,
  uint16_t payload_len)
{
  uint8_t raw[R2S_CONFORMANCE_RAW_CAP];
  uint16_t crc;
  uint16_t at = 0u;
  uint16_t i;
  uint16_t k;
  r2s_rcobs_encoder_t enc;
  uint8_t emit[R2S_RCOBS_MAX_EMIT];
  uint8_t n;

  if (payload_len > (uint16_t)sizeof(r2s_conformance_ready)) {
    return 0;
  }
  raw[0] = topic;
  raw[1] = seq;
  for (i = 0u; i < payload_len; i++) {
    raw[(uint16_t)(2u + i)] = payload[i];
  }
  crc = r2s_crc16_update_buf(R2S_CRC16_INIT, raw, (uint16_t)(2u + payload_len));
  raw[(uint16_t)(2u + payload_len)] = (uint8_t)(crc & 0xFFu);
  raw[(uint16_t)(3u + payload_len)] = (uint8_t)((crc >> 8u) & 0xFFu);
  r2s_rcobs_encoder_init(&enc);
  for (i = 0u; i < (uint16_t)(4u + payload_len); i++) {
    n = r2s_rcobs_encode_byte(&enc, raw[i], emit);
    for (k = 0u; k < n; k++) {
      out[at] = emit[k];
      at++;
    }
  }
  n = r2s_rcobs_encode_end(&enc, emit);
  for (k = 0u; k < n; k++) {
    out[at] = emit[k];
    at++;
  }
  out[at] = 0x00u;
  at++;
  return at;
}

/* Decodes one wire frame without its delimiter, checking the CRC. */
static int r2s_conformance_decode(
  uint8_t *wire, uint16_t wire_len, uint8_t *topic, uint8_t *seq,
  uint8_t *payload, uint16_t *payload_len)
{
  uint8_t *decoded;
  uint16_t decoded_len;
  uint16_t crc;
  uint16_t stored;
  uint16_t i;

  if (r2s_rcobs_decode(wire, wire_len, &decoded, &decoded_len) != R2S_RCOBS_OK) {
    return 1;
  }
  if (decoded_len < (uint16_t)(R2S_TX_OVERHEAD)) {
    return 1;
  }
  crc = r2s_crc16_update_buf(
    R2S_CRC16_INIT, decoded, (uint16_t)(decoded_len - 2u));
  stored = (uint16_t)(
    (uint16_t)decoded[(uint16_t)(decoded_len - 2u)] |
    ((uint16_t)decoded[(uint16_t)(decoded_len - 1u)] << 8u));
  if (crc != stored) {
    return 1;
  }
  *topic = decoded[0];
  *seq = decoded[1];
  *payload_len = (uint16_t)(decoded_len - (uint16_t)R2S_TX_OVERHEAD);
  for (i = 0u; i < *payload_len; i++) {
    payload[i] = decoded[(uint16_t)(2u + i)];
  }
  return 0;
}

/* True when the HELLO payload announces node with a zero token. The
 * features byte stays unchecked: it follows the build flags, which the
 * core's own suite pins. */
static int r2s_conformance_is_hello(
  const uint8_t *payload, uint16_t payload_len, const char *node)
{
  size_t name_len = strlen(node);
  uint32_t token;
  uint16_t max_frame;
  uint16_t rx_capacity;
  uint32_t tick_hz;

  if (payload_len != (uint16_t)(21u + name_len)) {
    return 0;
  }
  if (payload[0] != 0x02u || payload[1] != R2S_PROTOCOL_VERSION) {
    return 0;
  }
  token = (uint32_t)payload[3] | ((uint32_t)payload[4] << 8u) |
    ((uint32_t)payload[5] << 16u) | ((uint32_t)payload[6] << 24u);
  max_frame = (uint16_t)((uint16_t)payload[7] | ((uint16_t)payload[8] << 8u));
  rx_capacity = (uint16_t)((uint16_t)payload[9] | ((uint16_t)payload[10] << 8u));
  tick_hz = (uint32_t)payload[11] | ((uint32_t)payload[12] << 8u) |
    ((uint32_t)payload[13] << 16u) | ((uint32_t)payload[14] << 24u);
  if (token != 0u || max_frame != (uint16_t)R2S_MAX_FRAME ||
    rx_capacity != (uint16_t)R2S_FRAMER_RX_CAPACITY || tick_hz != (uint32_t)R2S_TICK_HZ ||
    payload[16] != 0u || payload[17] != 0u || payload[18] != 0u || payload[19] != 0u ||
    payload[20] != (uint8_t)name_len)
  {
    return 0;
  }
  return memcmp(payload + 21u, node, name_len) == 0;
}

/* True when buf holds exactly one frame, copied without its delimiter. */
static int r2s_conformance_one_frame(
  const uint8_t *buf, uint16_t len, uint8_t *wire, uint16_t *wire_len)
{
  uint16_t i;

  if (len < 2u || buf[len - 1u] != 0x00u) {
    return 0;
  }
  for (i = 0u; i < (uint16_t)(len - 1u); i++) {
    if (buf[i] == 0x00u) {
      return 0;
    }
    wire[i] = buf[i];
  }
  *wire_len = (uint16_t)(len - 1u);
  return 1;
}

/// Boots the core through the port and checks the handshake.
/**
 * \return 0 when every check passed, 1 otherwise, with a line printed.
 */
int r2s_conformance_run_handshake(void);

int r2s_conformance_run_handshake(void)
{
  static uint8_t tx[256];
  static uint8_t frame[32];
  static uint8_t wire[256];
  static uint8_t payload[64];
  uint16_t tx_len;
  uint16_t frame_len;
  uint16_t wire_len;
  uint16_t payload_len;
  uint16_t bound;
  uint16_t free_bytes;
  uint16_t i;
  uint8_t topic;
  uint8_t seq;

  r2s_conformance_hw_reset();
  /* The boot anchors just below the wrap, so the advance below crosses it
   * instead of landing far past it. */
  r2s_conformance_tick_near_wrap();
  R2S_CONFORMANCE_CHECK(
    r2s_session_configure_ram("demo", NULL, 0u) == R2S_OK);
  /* The report covers a whole frame, or the port blocks (0xFFFF). */
  free_bytes = r2s_port_tx_free();
  bound = r2s_tx_wire_bound((uint16_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD));
  R2S_CONFORMANCE_CHECK(free_bytes == 0xFFFFu || free_bytes >= bound);
  R2S_CONFORMANCE_CHECK(r2s_connected() == 0u);
  r2s_init();

  /* The boot puts one flush delimiter ahead of exactly one HELLO. */
  tx_len = r2s_conformance_tx_drain(tx, (uint16_t)sizeof(tx));
  R2S_CONFORMANCE_CHECK(tx_len >= 3u);
  R2S_CONFORMANCE_CHECK(tx[0] == 0x00u);
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_one_frame(tx + 1u, (uint16_t)(tx_len - 1u), wire, &wire_len));
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_decode(wire, wire_len, &topic, &seq, payload, &payload_len) ==
    0);
  R2S_CONFORMANCE_CHECK(topic == 0u && seq == 0u);
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_is_hello(payload, payload_len, r2s_conformance_node));

  /* Across the wrap the core re-announces once, with no flush. */
  r2s_conformance_tick_advance(1500u);
  r2s_spin_some();
  tx_len = r2s_conformance_tx_drain(tx, (uint16_t)sizeof(tx));
  R2S_CONFORMANCE_CHECK(tx[0] != 0x00u);
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_one_frame(tx, tx_len, wire, &wire_len));
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_decode(wire, wire_len, &topic, &seq, payload, &payload_len) ==
    0);
  R2S_CONFORMANCE_CHECK(topic == 0u && seq == 1u);
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_is_hello(payload, payload_len, r2s_conformance_node));

  /* READY with a nonzero token connects. */
  frame_len = r2s_conformance_encode(
    frame, 0u, 0u, r2s_conformance_ready, (uint16_t)sizeof(r2s_conformance_ready));
  R2S_CONFORMANCE_CHECK(frame_len != 0u);
  for (i = 0u; i < frame_len; i++) {
    r2s_conformance_rx_push(frame[i]);
    r2s_spin_some();
  }
  r2s_spin_some();
  R2S_CONFORMANCE_CHECK(r2s_connected() != 0u);
  R2S_CONFORMANCE_CHECK(r2s_session_token() == 1u);

  /* One heartbeat interval later a heartbeat goes out, carrying the
   * framer's counters. */
  r2s_conformance_tick_advance((uint32_t)R2S_HEARTBEAT_MS);
  r2s_spin_some();
  R2S_CONFORMANCE_CHECK(r2s_connected() != 0u);
  tx_len = r2s_conformance_tx_drain(tx, (uint16_t)sizeof(tx));
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_one_frame(tx, tx_len, wire, &wire_len));
  R2S_CONFORMANCE_CHECK(
    r2s_conformance_decode(wire, wire_len, &topic, &seq, payload, &payload_len) ==
    0);
  R2S_CONFORMANCE_CHECK(topic == 4u && payload_len == 8u);
  {
    const r2s_framer_counters_t *count = r2s_framer_counters();
    uint8_t want[8];

    want[0] = (uint8_t)(count->rx_frames & 0xFFu);
    want[1] = (uint8_t)((count->rx_frames >> 8u) & 0xFFu);
    want[2] = (uint8_t)(count->crc_errors & 0xFFu);
    want[3] = (uint8_t)((count->crc_errors >> 8u) & 0xFFu);
    want[4] = (uint8_t)(count->rx_overflows & 0xFFu);
    want[5] = (uint8_t)((count->rx_overflows >> 8u) & 0xFFu);
    want[6] = (uint8_t)(count->dropped_frames & 0xFFu);
    want[7] = (uint8_t)((count->dropped_frames >> 8u) & 0xFFu);
    R2S_CONFORMANCE_CHECK(memcmp(payload, want, sizeof(want)) == 0);
  }
  return 0;
}

#endif

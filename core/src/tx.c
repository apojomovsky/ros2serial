// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* tx: payload bytes in, one frame out through the port (spec/protocol.md,
 * sections 2 to 4). */
#include "r2s/r2s_tx.h"

#include <stddef.h>

#include "r2s/r2s_crc.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_rcobs.h"
#include "r2s/r2s_varint.h"

/* What r2s_port_tx_free() reports when the port may block. */
#define TX_FREE_BLOCKING 0xFFFFu

static struct
{
  uint8_t active;         /* a frame is open between begin and end */
  uint16_t payload_len;   /* the payload bytes the frame declared */
  uint16_t fed;           /* the payload bytes handed over so far */
  uint16_t crc;           /* over topic_id, seq and the payload (CHK-3) */
  r2s_rcobs_encoder_t enc;
  uint8_t chunk[R2S_TX_CHUNK];
  uint8_t chunk_len;
  uint8_t spin_used;      /* frames begun since the spin window opened */
  uint8_t spin_armed;     /* nonzero while a spin bounds transmits */
#ifdef R2S_TESTING
  uint16_t end_failures;  /* tx_end calls that returned non-OK */
#endif
} tx;

static void flush(void)
{
  /* A frame that ends on a chunk boundary leaves the chunk empty, and an
   * empty write is a call the port does not need. */
  if (tx.chunk_len > 0u) {
    r2s_port_write(tx.chunk, tx.chunk_len);
    tx.chunk_len = 0u;
  }
}

static void emit(uint8_t byte)
{
  tx.chunk[tx.chunk_len] = byte;
  tx.chunk_len++;
  if (tx.chunk_len == R2S_TX_CHUNK) {
    flush();
  }
}

static void encode(uint8_t byte)
{
  uint8_t out[R2S_RCOBS_MAX_EMIT];
  uint8_t written = r2s_rcobs_encode_byte(&tx.enc, byte, out);

  emit(out[0]);
  if (written > 1u) {
    emit(out[1]);
  }
}

uint16_t r2s_tx_wire_bound(uint16_t payload_len)
{
  uint16_t decoded = (uint16_t)(payload_len + R2S_TX_OVERHEAD);

  return (uint16_t)(decoded + decoded / 254u + 1u + 1u);
}

r2s_status_t r2s_tx_begin(uint8_t topic_id, uint8_t seq, uint16_t payload_len)
{
  uint16_t max_payload = (uint16_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD);
  uint16_t bound;
  uint16_t free_bytes;

  if (tx.active != 0u) {
    return R2S_ERR_TX_BUSY;
  }
  if (payload_len > max_payload) {
    return R2S_ERR_BOUNDS;
  }
  /* A spin shares one transmit budget across its answers, retries and
   * reports, so a flooding host cannot keep a blocking port writing. The
   * busy paths already cover a momentarily full link, so they cover the
   * spent budget the same way. Outside a spin every begin stands alone. */
  if (tx.spin_armed != 0u && tx.spin_used >= R2S_SPIN_MAX_TX) {
    return R2S_ERR_TX_BUSY;
  }
  /* The whole frame is reserved before the first byte moves: a port that
   * cannot take all of it now gets nothing, so no frame is left half-sent
   * and the caller never blocks on a slow link. */
  bound = r2s_tx_wire_bound(payload_len);
  free_bytes = r2s_port_tx_free();
  if (free_bytes != TX_FREE_BLOCKING && free_bytes < bound) {
    return R2S_ERR_TX_BUSY;
  }
  if (tx.spin_armed != 0u) {
    tx.spin_used++;
  }
  tx.active = 1u;
  tx.payload_len = payload_len;
  tx.fed = 0u;
  tx.crc = R2S_CRC16_INIT;
  tx.chunk_len = 0u;
  r2s_rcobs_encoder_init(&tx.enc);
  tx.crc = r2s_crc16_update(tx.crc, topic_id);
  tx.crc = r2s_crc16_update(tx.crc, seq);
  encode(topic_id);
  encode(seq);
  return R2S_OK;
}

void r2s_tx_spoil(void)
{
  /* A count past the declared length never matches it again, however many
   * bytes follow, and r2s_tx_begin() resets it. */
  tx.fed = (uint16_t)(tx.payload_len + 1u);
}

r2s_status_t r2s_tx_byte(uint8_t byte)
{
  if (tx.active == 0u) {
    return R2S_ERR_BOUNDS;
  }
  if (tx.fed >= tx.payload_len) {
    /* With a CRC the declared bytes would pass for a whole payload. */
    r2s_tx_spoil();
    return R2S_ERR_BOUNDS;
  }
  tx.crc = r2s_crc16_update(tx.crc, byte);
  encode(byte);
  tx.fed++;
  return R2S_OK;
}

void r2s_tx_builder_begin(r2s_tx_builder_t *b, uint8_t measure)
{
  b->measure = measure;
  b->count = 0u;
  b->status = R2S_OK;
}

void r2s_tx_builder_byte(r2s_tx_builder_t *b, uint8_t byte)
{
  if (b->status != R2S_OK) {
    return;
  }
  if (b->measure != 0u) {
    b->count++;
    return;
  }
  /* Only the measure length is read back, so the emit only tracks failure. */
  if (r2s_tx_byte(byte) != R2S_OK) {
    b->status = R2S_ERR_BOUNDS;
  }
}

void r2s_tx_builder_bytes(r2s_tx_builder_t *b, const uint8_t *data, uint16_t len)
{
  uint16_t i;

  if (b->status != R2S_OK) {
    return;
  }
  if (data == NULL && len > 0u) {
    b->status = R2S_ERR_BOUNDS;
    if (b->measure == 0u) {
      r2s_tx_spoil();
    }
    return;
  }
  if (b->measure != 0u) {
    b->count += (uint32_t)len;
    return;
  }
  /* The emit feeds the reserved frame byte for byte; the end check judges
   * a short one. */
  for (i = 0u; i < len; i++) {
    if (r2s_tx_byte(data[i]) != R2S_OK) {
      b->status = R2S_ERR_BOUNDS;
      return;
    }
  }
}

void r2s_tx_builder_u16(r2s_tx_builder_t *b, uint16_t value)
{
  r2s_tx_builder_byte(b, (uint8_t)(value & 0xFFu));
  r2s_tx_builder_byte(b, (uint8_t)((value >> 8u) & 0xFFu));
}

void r2s_tx_builder_u32(r2s_tx_builder_t *b, uint32_t value)
{
  r2s_tx_builder_u16(b, (uint16_t)(value & 0xFFFFu));
  r2s_tx_builder_u16(b, (uint16_t)((value >> 16u) & 0xFFFFu));
}

void r2s_tx_builder_varint(r2s_tx_builder_t *b, uint16_t value)
{
  uint8_t out[R2S_VARINT_MAX_BYTES];
  uint8_t n = r2s_varint_encode(value, out);

  r2s_tx_builder_bytes(b, out, n);
}

void r2s_tx_builder_string(r2s_tx_builder_t *b, const char *text, uint16_t len)
{
  r2s_tx_builder_varint(b, len);
  r2s_tx_builder_bytes(b, (const uint8_t *)text, len);
}

uint32_t r2s_tx_builder_len(const r2s_tx_builder_t *b)
{
  return b->count;
}

r2s_status_t r2s_tx_end(void)
{
  uint8_t out[R2S_RCOBS_MAX_EMIT];

  if (tx.active == 0u) {
#ifdef R2S_TESTING
    tx.end_failures++;
#endif
    return R2S_ERR_BOUNDS;
  }
  tx.active = 0u;
  if (tx.fed != tx.payload_len) {
    /* The payload is short of the one declared, past it or spoiled, so the
     * frame gets no CRC. Leaving it open would run the next frame into its
     * bytes: the delimiter cuts it off and the receiver drops it. */
    emit(0x00u);
    flush();
#ifdef R2S_TESTING
    tx.end_failures++;
#endif
    return R2S_ERR_BOUNDS;
  }
  encode((uint8_t)(tx.crc & 0xFFu));
  encode((uint8_t)(tx.crc >> 8u));
  (void)r2s_rcobs_encode_end(&tx.enc, out);
  emit(out[0]);
  emit(0x00u);
  flush();
  return R2S_OK;
}

r2s_status_t r2s_tx_flush_line(void)
{
  uint8_t delimiter = 0x00u;

  if (tx.active != 0u) {
    return R2S_ERR_BOUNDS;
  }
  if (r2s_port_tx_free() == 0u) {
    return R2S_ERR_TX_BUSY;
  }
  r2s_port_write(&delimiter, 1u);
  return R2S_OK;
}

void r2s_tx_note_spin_start(void)
{
  tx.spin_used = 0u;
  tx.spin_armed = 1u;
}

void r2s_tx_note_spin_end(void)
{
  tx.spin_armed = 0u;
}

uint8_t r2s_tx_spin_used(void)
{
  return tx.spin_used;
}

#ifdef R2S_TESTING
void r2s_tx_test_reset(void)
{
  tx.active = 0u;
  tx.payload_len = 0u;
  tx.fed = 0u;
  tx.crc = R2S_CRC16_INIT;
  tx.chunk_len = 0u;
  tx.spin_used = 0u;
  tx.spin_armed = 0u;
  tx.end_failures = 0u;
  r2s_rcobs_encoder_init(&tx.enc);
}

uint16_t r2s_tx_test_take_end_failures(void)
{
  uint16_t failures = tx.end_failures;

  tx.end_failures = 0u;
  return failures;
}
#endif

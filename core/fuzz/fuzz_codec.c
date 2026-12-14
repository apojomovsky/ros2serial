// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Fuzz target: the codec interpreter on arbitrary payloads. The first byte
 * picks the record, the second the narrow flag, the rest is the payload. The
 * decoder must accept or refuse every input without crashing, hanging or
 * touching memory past the message; the sanitizers are that oracle. Every
 * accepted payload must re-encode to its own bytes, so an asymmetric encoder
 * bug fails here instead of passing as wrong bytes on the wire. One known
 * normalization excuses a first-pass mismatch, documented, not a skipped
 * check. A narrow float64 NaN re-encodes to the canonical NaN: IEEE
 * 754 leaves a NaN payload to the implementation and [ENC-11] narrowing keeps
 * only that it stays a NaN, so the oracle requires the re-encoded form to be
 * a fixpoint instead. Stability is all the oracle asserts; the differential
 * matches check covers that a NaN stays a NaN. Struct padding never reaches
 * the wire, so the oracle compares payload bytes and never struct memory. */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "r2s/r2s_codec.h"
#include "r2s/r2s_port.h"

#include "fuzz_codec_table.h"

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

/* The encoder the interpreter shares its table with writes through the
 * port, which the decode-only run discards. */
void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  (void)buf;
  (void)len;
}

uint16_t r2s_port_tx_free(void)
{
  return 0xFFFFu;
}

/* Re-encodes an accepted payload and requires its own bytes back. A mismatch
 * on a narrow topic retries through the re-encoded form: the only known
 * source is a NaN the narrowing canonicalized, and its form must be stable.
 * A mismatch anywhere else, or an unstable form, is an encoder bug. */
static void check_round_trip(
  uint16_t type, const uint8_t *payload, uint16_t len, uint8_t narrow,
  fuzz_msg_union_t *msg)
{
  static uint8_t first[65535];
  static uint8_t second[65535];
  static fuzz_msg_union_t again;
  r2s_codec_out_t out = {first, (uint16_t)sizeof first, 0u, 0u};
  r2s_codec_out_t retry = {second, (uint16_t)sizeof second, 0u, 0u};
  uint16_t first_len;
  uint8_t field = 0u;

  if (r2s_codec_encode(&FUZZ_CODEC_TABLE, type, msg, narrow, &out, &field) != R2S_OK) {
    abort();
  }
  if (out.len == len && memcmp(first, payload, len) == 0) {
    return;
  }
  if (narrow == 0u) {
    abort();
  }
  first_len = out.len;
  memset(&again, 0, sizeof again);
  field = 0u;
  if (r2s_codec_decode(&FUZZ_CODEC_TABLE, type, first, first_len, narrow, &again, &field) !=
    R2S_OK)
  {
    abort();
  }
  field = 0u;
  if (r2s_codec_encode(&FUZZ_CODEC_TABLE, type, &again, narrow, &retry, &field) != R2S_OK) {
    abort();
  }
  if (retry.len != first_len || memcmp(second, first, first_len) != 0) {
    abort();
  }
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
  static fuzz_msg_union_t msg;
  uint16_t type;
  uint8_t narrow;
  uint8_t field = 0u;
  int8_t status;
  uint16_t len;

  if (size < 2u || size - 2u > 65535u) {
    return 0;
  }
  type = (uint16_t)(data[0] % FUZZ_CODEC_TYPE_COUNT);
  narrow = (uint8_t)(data[1] & 1u);
  len = (uint16_t)(size - 2u);
  memset(&msg, 0, sizeof msg);
  status = r2s_codec_decode(&FUZZ_CODEC_TABLE, type, data + 2u, len, narrow, &msg, &field);
  if (status == R2S_OK) {
    check_round_trip(type, data + 2u, len, narrow, &msg);
  } else if (status != R2S_ERR_BOUNDS && status != R2S_ERR_DECODE) {
    abort();
  }
  return 0;
}

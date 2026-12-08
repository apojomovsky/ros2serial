// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Conformance: every message vector through the codec interpreter, decoding
 * the payload and encoding it back. The tables come from r2s-gen
 * (tools/unity_runner.py), so bundled and custom types run the same check:
 * a reject vector must fail with its rule, and any other vector must
 * round-trip byte-identically. */
#include <string.h>

#include "bytes.h"
#include "r2s/r2s_codec.h"
#include "unity.h"
#include "vectors.h"

void r2s_vec_check_messages(const r2s_vec_messages_t *v)
{
  char label[256];
  uint8_t field = 0xFFu;
  int8_t status;
  r2s_codec_out_t out = {r2s_vec_out, v->payload_len, 0u, 0u};

  snprintf(label, sizeof label, "%s [%s]", v->where, v->covers);
  status = r2s_codec_decode(
    &R2S_VEC_TABLE, v->type_index, v->payload, v->payload_len, v->narrow, r2s_vec_storage,
    &field);
  if (v->rejects != NULL) {
    if (strcmp(v->rejects, "ENC-16") == 0) {
      TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_ERR_BOUNDS, status, label);
    } else {
      TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_ERR_DECODE, status, label);
    }
    return;
  }
  TEST_ASSERT_EQUAL_INT8_MESSAGE(R2S_OK, status, label);
  TEST_ASSERT_EQUAL_INT8_MESSAGE(
    R2S_OK,
    r2s_codec_encode(&R2S_VEC_TABLE, v->type_index, r2s_vec_storage, v->narrow, &out, &field),
    label);
  R2S_ASSERT_BYTES(v->payload, v->payload_len, r2s_vec_out, out.len, label);
}

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* params: the MCU side of the parameters channel. The table below is the
 * firmware's live values; the session calls in for channel 3 frames. */
#include "r2s/r2s_params.h"

#include <float.h>
#include <string.h>

#include "r2s/r2s.h"
#include "r2s/r2s_tx.h"
#include "r2s/r2s_varint.h"

#ifdef R2S_WITH_PARAMS
static struct
{
  r2s_param_t *table;
  uint8_t count;
} params;

#if DBL_MANT_DIG == FLT_MANT_DIG
/* Widening the binary32 this build holds to the binary64 a parameter
 * travels as ([PAR-3]), which is exact, into 8 little-endian bytes. A
 * binary32 denormal normalizes, since the wider type holds it exactly.
 * The widening is the codec's, assembled bytewise on any target. */
static void widen_binary32(uint32_t bits, uint8_t out[8])
{
  uint32_t sign = bits >> 31u;
  uint32_t exp = (bits >> 23u) & 0xFFu;
  uint32_t mant = bits & 0x7FFFFFu;
  uint32_t hi;
  uint32_t lo;

  if (exp == 0xFFu) {
    hi = (sign << 31u) | ((uint32_t)0x7FFu << 20u) | (mant >> 3u);
    lo = (mant & 7u) << 29u;
  } else if (exp == 0u) {
    if (mant == 0u) {
      hi = sign << 31u;
      lo = 0u;
    } else {
      uint32_t places = 0u;

      while ((mant & 0x800000u) == 0u) {
        mant <<= 1u;
        places++;
      }
      mant &= 0x7FFFFFu;
      hi = (sign << 31u) | (((uint32_t)897u - places) << 20u) | (mant >> 3u);
      lo = (mant & 7u) << 29u;
    }
  } else {
    hi = (sign << 31u) | ((exp + (uint32_t)896u) << 20u) | (mant >> 3u);
    lo = (mant & 7u) << 29u;
  }
  out[0] = (uint8_t)(lo & 0xFFu);
  out[1] = (uint8_t)((lo >> 8u) & 0xFFu);
  out[2] = (uint8_t)((lo >> 16u) & 0xFFu);
  out[3] = (uint8_t)((lo >> 24u) & 0xFFu);
  out[4] = (uint8_t)(hi & 0xFFu);
  out[5] = (uint8_t)((hi >> 8u) & 0xFFu);
  out[6] = (uint8_t)((hi >> 16u) & 0xFFu);
  out[7] = (uint8_t)((hi >> 24u) & 0xFFu);
}
#endif

/* One DECLARE frame's fields (PAR-7): the opcode, the walk index, the type
 * and flags, the name as its length varint and bytes, and the default the
 * table holds: the scalar width, or the length varint and the bytes for a
 * string. */
void r2s_params_write_declare(
  r2s_tx_builder_t *b, uint8_t index, const r2s_param_t *param)
{
  size_t name_len = strlen(param->name);
  uint16_t i;

  r2s_tx_builder_byte(b, R2S_PARAM_OP_DECLARE);
  r2s_tx_builder_byte(b, index);
  r2s_tx_builder_byte(b, param->type);
  r2s_tx_builder_byte(b, param->flags);
  r2s_tx_builder_string(b, param->name, (uint16_t)name_len);
  if (param->type == R2S_PARAM_BOOL) {
    r2s_tx_builder_byte(b, param->initial.b);
  } else if (param->type == R2S_PARAM_I64) {
    /* The bits move as integers, never as float arithmetic. */
    uint64_t bits = 0u;

    memcpy(&bits, &param->initial.i, 8u);
    for (i = 0u; i < 8u; i++) {
      r2s_tx_builder_byte(b, (uint8_t)(bits >> (i * 8u)));
    }
  } else if (param->type == R2S_PARAM_F64) {
#if DBL_MANT_DIG == FLT_MANT_DIG
    uint32_t held = 0u;
    uint8_t wide[8];

    memcpy(&held, &param->initial.f, sizeof held);
    widen_binary32(held, wide);
    r2s_tx_builder_bytes(b, wide, (uint16_t)sizeof wide);
#else
    uint64_t bits = 0u;

    memcpy(&bits, &param->initial.f, sizeof bits);
    for (i = 0u; i < 8u; i++) {
      r2s_tx_builder_byte(b, (uint8_t)(bits >> (i * 8u)));
    }
#endif
  } else {
    size_t text_len = strlen(param->initial.s);

    r2s_tx_builder_string(b, param->initial.s, (uint16_t)text_len);
  }
}

/* Whether the entry can be announced and answered: a name, a known type,
 * clean flags, a default the type allows, and a DECLARE frame that fits. A
 * string default longer than its bound would answer what no SET may match,
 * so the table is refused instead of announcing a lie. */
static r2s_status_t check_entry(const r2s_param_t *param)
{
  size_t len;

  if (param->name == NULL || strlen(param->name) > R2S_VARINT_MAX) {
    return R2S_ERR_BOUNDS;
  }
  if (param->type > R2S_PARAM_STRING) {
    return R2S_ERR_BOUNDS;
  }
  if ((param->flags & (uint8_t) ~R2S_PARAM_READONLY) != 0u) {
    return R2S_ERR_BOUNDS;
  }
  if (param->type == R2S_PARAM_BOOL) {
    if (param->initial.b > 1u) {
      return R2S_ERR_BOUNDS;
    }
  } else if (param->type == R2S_PARAM_STRING) {
    if (param->initial.s == NULL || param->value.s == NULL) {
      return R2S_ERR_BOUNDS;
    }
    len = strlen(param->initial.s);
    if (len > param->bound) {
      return R2S_ERR_BOUNDS;
    }
  }
  /* The walk answer measures the same writer, so a default that fits
   * here fits there. */
  {
    r2s_tx_builder_t measure;

    r2s_tx_builder_begin(&measure, 1u);
    r2s_params_write_declare(&measure, 0u, param);
    if (r2s_tx_builder_len(&measure) > (uint32_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD)) {
      return R2S_ERR_BOUNDS;
    }
  }
  return R2S_OK;
}

r2s_status_t r2s_params_configure(r2s_param_t *params_table, uint8_t count)
{
  uint8_t i;

  if (count > 0u && params_table == NULL) {
    return R2S_ERR_BOUNDS;
  }
  for (i = 0u; i < count; i++) {
    if (check_entry(&params_table[i]) != R2S_OK) {
      return R2S_ERR_BOUNDS;
    }
  }
  /* The live values start as the defaults, so a reconfiguration and a
   * reboot answer the same DECLARE. */
  for (i = 0u; i < count; i++) {
    r2s_param_t *entry = &params_table[i];

    if (entry->type == R2S_PARAM_BOOL) {
      entry->value.b = entry->initial.b;
    } else if (entry->type == R2S_PARAM_I64) {
      entry->value.i = entry->initial.i;
    } else if (entry->type == R2S_PARAM_F64) {
      entry->value.f = entry->initial.f;
    } else {
      size_t len = strlen(entry->initial.s);

      memcpy(entry->value.s, entry->initial.s, len);
      entry->value.s[len] = '\0';
    }
  }
  params.table = params_table;
  params.count = count;
  return R2S_OK;
}

uint8_t r2s_params_count(void)
{
  return params.count;
}

const r2s_param_t * r2s_params_get(uint8_t index)
{
  if (index >= params.count) {
    return NULL;
  }
  return &params.table[index];
}

/* The length of the string value: the varint must parse, name exactly its
 * bytes, and carry no NUL, or the value breaks its type's rule (PAR-3). */
static int string_len(const uint8_t *value, uint16_t len, uint16_t *out)
{
  uint16_t text_len;
  uint8_t used;
  uint16_t i;

  if (r2s_varint_decode(value, len, &text_len, &used) != R2S_VARINT_OK) {
    return 0;
  }
  if ((uint32_t)used + (uint32_t)text_len != (uint32_t)len) {
    return 0;
  }
  for (i = 0u; i < text_len; i++) {
    if (value[(uint16_t)(used + i)] == 0u) {
      return 0;
    }
  }
  *out = text_len;
  return 1;
}

int r2s_params_check_set(uint8_t index, const uint8_t *value, uint16_t len)
{
  const r2s_param_t *param;
  uint16_t text_len;

  if (index >= params.count) {
    return R2S_PARAM_UNKNOWN_INDEX;
  }
  param = &params.table[index];
  if (param->type == R2S_PARAM_BOOL) {
    if (len != 1u) {
      return R2S_PARAM_BAD_TYPE_OR_LENGTH;
    }
    if (value[0] > 1u) {
      return -1;
    }
  } else if (param->type == R2S_PARAM_I64 || param->type == R2S_PARAM_F64) {
    if (len != 8u) {
      return R2S_PARAM_BAD_TYPE_OR_LENGTH;
    }
  } else {
    /* A string value the encoding cannot carry is refused (PAR-3). */
    if (!string_len(value, len, &text_len)) {
      return -1;
    }
    if ((param->flags & R2S_PARAM_READONLY) != 0u) {
      return R2S_PARAM_READONLY_STATUS;
    }
    /* One past the bound is out of range (PAR-5). */
    if (text_len > param->bound) {
      return R2S_PARAM_OUT_OF_RANGE;
    }
  }
  if ((param->flags & R2S_PARAM_READONLY) != 0u) {
    return R2S_PARAM_READONLY_STATUS;
  }
  return R2S_PARAM_APPLIED;
}

#if DBL_MANT_DIG == FLT_MANT_DIG
/* Narrowing a binary64 to the binary32 this build holds, with
 * roundTiesToEven ([ENC-11]), from its two little-endian halves. Only
 * integer shifts and compares: the core never computes with floats. The
 * rounding is the codec's, on the value a SET carries ([PAR-3]). */
static uint32_t narrow_binary64(const uint8_t *value)
{
  uint32_t lo = 0u;
  uint32_t hi = 0u;
  uint16_t i;

  for (i = 0u; i < 4u; i++) {
    lo |= (uint32_t)value[i] << (i * 8u);
    hi |= (uint32_t)value[4u + i] << (i * 8u);
  }
  {
    uint32_t sign = hi >> 31u;
    uint32_t exp = (hi >> 20u) & 0x7FFu;
    uint32_t mhi = hi & 0xFFFFFu;

    if (exp == 0x7FFu) {
      if ((mhi | lo) == 0u) {
        return (sign << 31u) | 0x7F800000u;
      }
      return (sign << 31u) | 0x7FC00000u;
    }
    if (exp == 0u) {
      return sign << 31u;
    }
    if (exp >= 0x47Fu) {
      return (sign << 31u) | 0x7F800000u;
    }
    if (exp >= 0x381u) {
      uint32_t kept = (mhi << 3u) | (lo >> 29u);
      uint32_t rest = lo & 0x1FFFFFFFu;
      uint32_t out_exp = exp - 896u;

      if (rest > 0x10000000u || (rest == 0x10000000u && (kept & 1u) != 0u)) {
        kept++;
        if (kept == 0x800000u) {
          kept = 0u;
          out_exp++;
        }
      }
      if (out_exp >= 0xFFu) {
        return (sign << 31u) | 0x7F800000u;
      }
      return (sign << 31u) | (out_exp << 23u) | kept;
    }
    {
      uint32_t fhi = mhi | 0x100000u;
      uint32_t shift = 926u - exp;
      uint32_t count;
      uint32_t guard;
      uint32_t sticky;

      if (shift > 52u) {
        return sign << 31u;
      }
      if (shift < 32u) {
        count = (lo >> shift) | (fhi << (32u - shift));
        guard = (lo >> (shift - 1u)) & 1u;
        sticky = lo & ((1u << (shift - 1u)) - 1u);
      } else if (shift == 32u) {
        count = fhi;
        guard = (lo >> 31u) & 1u;
        sticky = lo & 0x7FFFFFFFu;
      } else {
        count = fhi >> (shift - 32u);
        guard = (fhi >> (shift - 33u)) & 1u;
        sticky = (fhi & ((1u << (shift - 33u)) - 1u)) | (lo == 0u ? 0u : 1u);
      }
      if (guard != 0u && (sticky != 0u || (count & 1u) != 0u)) {
        count++;
      }
      if (count == 0x800000u) {
        return (sign << 31u) | 0x00800000u;
      }
      return (sign << 31u) | count;
    }
  }
}
#endif

/* The 8 wire bytes as a native 64-bit value: values travel little-endian
 * while the struct holds the target's order ([PAR-3]). */
static uint64_t wire_u64(const uint8_t *value)
{
  uint64_t bits = 0u;
  uint16_t i;

  for (i = 0u; i < 8u; i++) {
    bits |= (uint64_t)value[i] << (i * 8u);
  }
  return bits;
}

void r2s_params_store(uint8_t index, const uint8_t *value, uint16_t len)
{
  /* The caller checked the value above, so the copy cannot overflow.
   * Doubles move with memcpy, never with float arithmetic, which the zone
   * check forbids. */
  r2s_param_t *param = &params.table[index];

  if (param->type == R2S_PARAM_BOOL) {
    param->value.b = value[0];
  } else if (param->type == R2S_PARAM_I64) {
    uint64_t bits = wire_u64(value);

    memcpy(&param->value.i, &bits, 8u);
  } else if (param->type == R2S_PARAM_F64) {
#if DBL_MANT_DIG == FLT_MANT_DIG
    uint32_t bits = narrow_binary64(value);

    memcpy(&param->value.f, &bits, sizeof bits);
#else
    uint64_t bits = wire_u64(value);

    memcpy(&param->value.f, &bits, sizeof bits);
#endif
  } else {
    uint16_t text_len = 0u;

    (void)string_len(value, len, &text_len);
    memcpy(param->value.s, value + (len - text_len), text_len);
    param->value.s[text_len] = '\0';
  }
}

/* The DECLARE payload length for the entry at index, or 0 when the entry is
 * missing. The session reserves the frame from this before streaming it, so
 * no buffer holds a frame. */
uint16_t r2s_params_declare_len(uint8_t index)
{
  r2s_tx_builder_t measure;

  if (index >= params.count) {
    return 0u;
  }
  r2s_tx_builder_begin(&measure, 1u);
  r2s_params_write_declare(&measure, index, &params.table[index]);
  return (uint16_t)r2s_tx_builder_len(&measure);
}
#endif

#ifdef R2S_TESTING
void r2s_params_test_reset(void)
{
#ifdef R2S_WITH_PARAMS
  params.table = NULL;
  params.count = 0u;
#endif
}
#endif

#if !defined(R2S_WITH_PARAMS) && !defined(R2S_TESTING)
/* ISO C needs at least one declaration in a translation unit. */
typedef int r2s_params_unused;
#endif

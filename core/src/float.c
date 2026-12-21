// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* float: the shared binary32/binary64 conversion (spec/protocol.md,
 * [ENC-11]). Pure integer math over the bit halves, called from the codec
 * and the parameters. */
#include "r2s/r2s_float.h"

uint32_t r2s_binary32_from_binary64(uint32_t hi, uint32_t lo)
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
    /* A binary64 denormal is far below half the smallest binary32
     * subnormal, so it rounds to a zero of the same sign. */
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
    /* A result below the smallest normal: round the 53-bit significand,
     * implicit 1 included, to a subnormal count. This block sees biased
     * exponents 1 to 896 only, so shift runs 30 to 925 and never 0. */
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
      /* Shifting a 32-bit value by 32 is undefined, so this case
       * drops the whole low half into the guard and sticky bits. */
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

void r2s_binary64_from_binary32(uint32_t bits, uint8_t out[8])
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

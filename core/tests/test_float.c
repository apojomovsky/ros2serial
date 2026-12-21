// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The shared binary32/binary64 conversion: one table per direction pinning
 * the rounding the codec and the parameters both rely on. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "r2s/r2s_float.h"
#include "unity.h"

/* covers: ENC-11, PAR-3 */
void test_float_narrow_rounds_binary64_to_binary32(void)
{
  /* Each row is the binary64 as its two halves and the binary32 [ENC-11]
   * makes of it. The halves keep the test free of 64-bit types, the way
   * the core stays free of them. */
  static const struct
  {
    uint32_t hi;
    uint32_t lo;
    uint32_t want;
  } rows[] = {
    /* 1.5 */
    {0x3FF80000u, 0x00000000u, 0x3FC00000u},
    /* -2.0 */
    {0xC0000000u, 0x00000000u, 0xC0000000u},
    /* A tie keeps the even mantissa. */
    {0x3FF00000u, 0x10000000u, 0x3F800000u},
    /* A tie above the middle rounds to the even mantissa above. */
    {0x3FF00000u, 0x30000000u, 0x3F800002u},
    /* The largest finite binary32. */
    {0x47EFFFFFu, 0xE0000000u, 0x7F7FFFFFu},
    /* Too large becomes an infinity of the same sign. */
    {0x47F2CED3u, 0x2A16A1B1u, 0x7F800000u},
    {0xC7F2CED3u, 0x2A16A1B1u, 0xFF800000u},
    /* Rounding at the top overflows to infinity. */
    {0x47EFFFFFu, 0xF0000000u, 0x7F800000u},
    /* A tie below the smallest normal rounds up into it. */
    {0x380FFFFFu, 0xE0000000u, 0x00800000u},
    /* The smallest normal. */
    {0x38100000u, 0x00000000u, 0x00800000u},
    /* The smallest subnormal. */
    {0x36A00000u, 0x00000000u, 0x00000001u},
    /* A subnormal tie rounds to the even count above. */
    {0x36A80000u, 0x00000000u, 0x00000002u},
    /* A subnormal tie on an even count stays. */
    {0x36B40000u, 0x00000000u, 0x00000002u},
    /* A subnormal tie on an odd count rounds up. */
    {0x36BC0000u, 0x00000000u, 0x00000004u},
    /* Just above a tie, the sticky bit rounds up. */
    {0x36B40000u, 0x00000001u, 0x00000003u},
    /* A tie at 2^-150 rounds to zero. */
    {0x36900000u, 0x00000000u, 0x00000000u},
    /* Binary64 denormals are far below half the smallest binary32
     * subnormal, so they round to a zero of the same sign. */
    {0x00000000u, 0x00000001u, 0x00000000u},
    {0x80000000u, 0x00000001u, 0x80000000u},
    /* Binary64 normals far below the smallest binary32 subnormal. */
    {0x00100000u, 0x00000000u, 0x00000000u},
    /* Zeros keep their sign. */
    {0x80000000u, 0x00000000u, 0x80000000u},
    {0x00000000u, 0x00000000u, 0x00000000u},
    /* Infinities cross unchanged. */
    {0x7FF00000u, 0x00000000u, 0x7F800000u},
    {0xFFF00000u, 0x00000000u, 0xFF800000u},
    /* A NaN stays a quiet NaN of the same sign. */
    {0x7FF80000u, 0x00000000u, 0x7FC00000u},
    {0xFFF80000u, 0x00000000u, 0xFFC00000u},
  };
  char label[64];
  uint16_t i;

  for (i = 0u; i < (uint16_t)(sizeof rows / sizeof rows[0]); i++) {
    uint32_t got = r2s_binary32_from_binary64(rows[i].hi, rows[i].lo);

    snprintf(label, sizeof label, "narrow row %u", (unsigned)i);
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(rows[i].want, got, label);
  }
}

/* covers: ENC-11, PAR-3 */
void test_float_widen_restores_binary64_exactly(void)
{
  /* Each row is the binary32 and the binary64 [ENC-11] widens it to, as
   * 8 little-endian bytes. A binary32 denormal normalizes, since the
   * wider type holds it exactly. */
  static const struct
  {
    uint32_t bits;
    uint8_t want[8];
  } rows[] = {
    /* Signed zeros stay signed. */
    {0x00000000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u}},
    {0x80000000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x80u}},
    /* 1.5 */
    {0x3FC00000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0xF8u, 0x3Fu}},
    /* -2.0 */
    {0xC0000000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0xC0u}},
    /* The smallest normal. */
    {0x00800000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x10u, 0x38u}},
    /* The smallest subnormal normalizes into the wider type. */
    {0x00000001u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0xA0u, 0x36u}},
    /* A larger subnormal normalizes with fewer places. */
    {0x00400000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x38u}},
    /* The largest finite binary32. */
    {0x7F7FFFFFu, {0x00u, 0x00u, 0x00u, 0xE0u, 0xFFu, 0xFFu, 0xEFu, 0x47u}},
    /* Infinities cross unchanged. */
    {0x7F800000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0xF0u, 0x7Fu}},
    {0xFF800000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0xF0u, 0xFFu}},
    /* A NaN stays a NaN of the same sign. */
    {0x7FC00000u, {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0xF8u, 0x7Fu}},
  };
  char label[64];
  uint16_t i;

  for (i = 0u; i < (uint16_t)(sizeof rows / sizeof rows[0]); i++) {
    uint8_t got[8];

    snprintf(label, sizeof label, "widen row %u", (unsigned)i);
    r2s_binary64_from_binary32(rows[i].bits, got);
    R2S_ASSERT_BYTES(rows[i].want, 8u, got, 8u, label);
  }
  /* Exact values narrow back to themselves. */
  for (i = 0u; i < (uint16_t)(sizeof rows / sizeof rows[0]); i++) {
    uint32_t hi = (uint32_t)rows[i].want[4] | ((uint32_t)rows[i].want[5] << 8u) |
      ((uint32_t)rows[i].want[6] << 16u) | ((uint32_t)rows[i].want[7] << 24u);
    uint32_t lo = (uint32_t)rows[i].want[0] | ((uint32_t)rows[i].want[1] << 8u) |
      ((uint32_t)rows[i].want[2] << 16u) | ((uint32_t)rows[i].want[3] << 24u);

    /* A NaN narrows to the shared quiet payload, not to its own bits. */
    if (rows[i].bits == 0x7FC00000u) {
      continue;
    }
    snprintf(label, sizeof label, "round-trip row %u", (unsigned)i);
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(
      rows[i].bits, r2s_binary32_from_binary64(hi, lo), label);
  }
}

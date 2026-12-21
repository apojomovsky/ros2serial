// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Binary32/binary64 conversion with roundTiesToEven (spec/protocol.md,
 * [ENC-11]). The codec and the parameters share it, so a rounding fix
 * reaches both. Only integer shifts and compares: the core never computes
 * with floats. */
#ifndef R2S_FLOAT_H
#define R2S_FLOAT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Narrows a binary64 to binary32 with roundTiesToEven.
/**
 * The value arrives as its two halves, so no 64-bit type crosses the
 * interface. A finite value too large for binary32 becomes an infinity of
 * the same sign, a finite value below the smallest normal becomes the
 * smallest normal, a subnormal or a zero of the same sign, and a NaN
 * stays a quiet NaN of the same sign.
 *
 * \param[in] hi the high 32 bits of the binary64.
 * \param[in] lo the low 32 bits of the binary64.
 * \return The binary32 bits.
 */
uint32_t r2s_binary32_from_binary64(uint32_t hi, uint32_t lo);

/// Widens a binary32 to binary64, which is exact.
/**
 * The value leaves as 8 little-endian bytes. A binary32 denormal
 * normalizes into the binary64, since the wider type holds it exactly.
 *
 * \param[in] bits the binary32 bits.
 * \param[out] out where to write the 8 little-endian bytes.
 * \pre out holds 8 bytes.
 */
void r2s_binary64_from_binary32(uint32_t bits, uint8_t out[8]);

#ifdef __cplusplus
}
#endif

#endif

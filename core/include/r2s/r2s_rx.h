// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* rx: the optional receive ring. Compiled only with R2S_WITH_RX_RING, for a
 * port whose UART interrupt has no ring of its own: the interrupt hands bytes
 * to r2s_rx_push() and the core provides r2s_port_read()
 * (docs/00-design.md, "Receiving and sending bytes"). */
#ifndef R2S_RX_H
#define R2S_RX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef R2S_WITH_RX_RING

/// Slots in the ring.
/**
 * A power of two so an index masks instead of dividing. One slot stays empty,
 * so a full ring never looks like an empty one. The default holds the wire
 * form of a default-maximum frame (130 bytes).
 */
#ifndef R2S_RX_RING_SIZE
#define R2S_RX_RING_SIZE 256
#endif

#if R2S_RX_RING_SIZE < 2 || R2S_RX_RING_SIZE > 256
#error "R2S_RX_RING_SIZE is a slot count from 2 to 256"
#endif
#if (R2S_RX_RING_SIZE & (R2S_RX_RING_SIZE - 1)) != 0
#error "R2S_RX_RING_SIZE is a power of two"
#endif

/// The bytes the ring holds.
#define R2S_RX_RING_CAPACITY (R2S_RX_RING_SIZE - 1)

/// Orders the buffer access before the index that publishes it.
/**
 * A compiler barrier on GCC and Clang, empty elsewhere. It stops the
 * compiler moving a slot access past the index store that publishes it; a
 * port whose core also reorders at runtime defines its own barrier first.
 */
#ifndef R2S_MEMORY_BARRIER
#if defined(__GNUC__) || defined(__clang__)
#define R2S_MEMORY_BARRIER() __asm__ volatile("" ::: "memory")
#else
#define R2S_MEMORY_BARRIER() ((void)0)
#endif
#endif

/// Adds one received byte.
/**
 * The only ISR-safe core call, and never blocking: a byte that arrives on
 * a full ring is dropped, so the framer learns of the loss from a
 * delimiter resync or a bad CRC, which is all a port can report.
 *
 * \param[in] byte the received byte.
 */
void r2s_rx_push(uint8_t byte);

#endif /* R2S_WITH_RX_RING */

#ifdef R2S_TESTING
/// Resets the ring for host test builds.
/**
 * The same reset, as r2s_test_reset() calls it. Declared without the ring
 * too, where it has no state to clear.
 */
void r2s_rx_test_reset(void);
#endif

#ifdef __cplusplus
}
#endif

#endif

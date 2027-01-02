// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* tx: payload bytes in, one frame out through the port. The session and the
 * codec feed it a byte at a time, so no buffer holds a frame: the CRC and the
 * rCOBS encoder run as the bytes pass, and at most R2S_TX_CHUNK of them wait
 * for the port (spec/protocol.md, sections 2 to 4; docs/00-design.md,
 * "Receiving and sending bytes"). */
#ifndef R2S_TX_H
#define R2S_TX_H

#include <stdint.h>

#include "r2s/r2s.h"

#ifdef __cplusplus
extern "C" {
#endif

/// The bytes a frame adds around its payload: topic_id, seq and crc16 (FRM-2).
#define R2S_TX_OVERHEAD 4u

/// How many encoded bytes wait for the port before a write.
/**
 * Every write is at most this long, so a slow link is served in small pieces
 * and the frame never needs a buffer of its own.
 */
#ifndef R2S_TX_CHUNK
#define R2S_TX_CHUNK 8
#endif

/// Frames sent per r2s_spin_some() call.
/**
 * The solicited answers, the retries, the heartbeat and the error reports of
 * one spin share this budget, so a host in a retry loop cannot keep a
 * blocking port writing for the whole receive budget. Frames a spin cannot
 * send wait for later spins, and the host retry rules already cover the
 * wait. Two answers fit one spin, so one request that earns a pair, an ack
 * with its reply, still goes out together.
 */
#ifndef R2S_SPIN_MAX_TX
#define R2S_SPIN_MAX_TX 2u
#endif

#if R2S_SPIN_MAX_TX < 1 || R2S_SPIN_MAX_TX > 255
#error "R2S_SPIN_MAX_TX is a per-spin frame count from 1 to 255"
#endif

/// Opens the per-spin transmit window.
/**
 * Resets the count of frames begun in this spin and arms the
 * R2S_SPIN_MAX_TX bound, so r2s_spin_some() shares one budget across its
 * answers, retries, heartbeat and error reports. Firmware never calls it;
 * the spin owns the window it measures.
 */
void r2s_tx_note_spin_start(void);

/// Closes the per-spin transmit window.
/**
 * Disarms the R2S_SPIN_MAX_TX bound, so publishes and logs outside the spin
 * stand alone again. Firmware never calls it; the spin owns the window it
 * measures.
 */
void r2s_tx_note_spin_end(void);

/// Frames begun since the spin window opened.
/**
 * The spin reads it to leave RX bytes queued once the budget is spent, so
 * the rest waits for later spins instead of writing on a blocking port.
 *
 * \return How many frames began since r2s_tx_note_spin_start().
 */
uint8_t r2s_tx_spin_used(void);

#if R2S_TX_CHUNK < 1 || R2S_TX_CHUNK > 255
#error "R2S_TX_CHUNK is a byte count from 1 to 255"
#endif

/// The most bytes the wire form of a frame with payload_len payload bytes takes.
/**
 * Delimiter included: the [COB-8] bound of the decoded frame plus the
 * delimiter. r2s_tx_begin() reserves this many from the port before it
 * writes anything.
 *
 * \param[in] payload_len how many payload bytes the frame will carry.
 * \return The wire bound in bytes.
 * \pre payload_len is at most R2S_MAX_FRAME - R2S_TX_OVERHEAD, which is what
 * r2s_tx_begin() accepts.
 */
uint16_t r2s_tx_wire_bound(uint16_t payload_len);

/// Starts a frame on topic_id with sequence seq.
/**
 * Reserves the whole frame's space from the port first and writes nothing
 * unless it gets all of it, so a publish never blocks and never leaves half
 * a frame on the wire.
 *
 * \param[in] topic_id the frame's topic.
 * \param[in] seq the frame's sequence number.
 * \param[in] payload_len how many payload bytes will follow.
 * \return R2S_OK, R2S_ERR_TX_BUSY, writing nothing, when a frame is
 * already active or the port cannot take the frame now, or R2S_ERR_BOUNDS,
 * writing nothing, when the frame would be longer than R2S_MAX_FRAME
 * (FRM-11).
 */
r2s_status_t r2s_tx_begin(uint8_t topic_id, uint8_t seq, uint16_t payload_len);

/// Adds one payload byte to the active frame, in order.
/**
 * \param[in] byte the next payload byte.
 * \return R2S_OK, or R2S_ERR_BOUNDS, writing nothing, when there is no active
 * frame, its payload already holds the payload_len bytes r2s_tx_begin()
 * declared, or r2s_tx_spoil() marked the frame, which refuses every byte
 * after the mark. A byte refused past the declared length also makes
 * r2s_tx_end() cut the frame off.
 */
r2s_status_t r2s_tx_byte(uint8_t byte);

/// Marks the active frame as wrong, so r2s_tx_end() cuts it off.
/**
 * For a sender that fails midway: the count of bytes fed cannot show the
 * failure when it comes after exactly the declared payload. The frame takes
 * no more bytes: r2s_tx_byte() refuses each one, even short of the declared
 * payload. Without an active frame it does nothing.
 */
void r2s_tx_spoil(void);

/// Ends the active frame.
/**
 * Encodes the CRC, ends the rCOBS encoding, writes the delimiter and flushes
 * the bytes the chunk still holds. A frame fed fewer or more payload bytes
 * than declared, or marked by r2s_tx_spoil(), is cut off at a delimiter
 * without its CRC, so the receiver drops it instead of gluing the next frame
 * onto its bytes.
 *
 * \return R2S_OK, or R2S_ERR_BOUNDS when there is no active frame, the
 * payload bytes fed were fewer or more than declared, or the frame was
 * marked by r2s_tx_spoil().
 */
r2s_status_t r2s_tx_end(void);

/// A frame builder: one field pass counts in measure mode, writes in emit.
/**
 * The system senders run their field code twice over the same calls: once
 * counting, once writing, so the length r2s_tx_begin() reserves always
 * matches the bytes the emit pass feeds. A failed write keeps the first
 * error in status and skips the rest; r2s_tx_end() then cuts the frame off
 * and fails, so the caller holds its seq.
 */
typedef struct
{
  uint8_t measure;      ///< Nonzero while counting, zero while writing.
  uint32_t count;       ///< Bytes counted or fed so far.
  r2s_status_t status;  ///< The first emit error, R2S_OK while clean.
} r2s_tx_builder_t;

/// Starts a builder pass over the sender's field code.
/**
 * \param[out] b the builder to start.
 * \param[in] measure nonzero to count bytes, zero to write them.
 */
void r2s_tx_builder_begin(r2s_tx_builder_t *b, uint8_t measure);

/// Feeds one field byte to the builder.
/**
 * Counts the byte in measure mode; writes it with r2s_tx_byte() in emit
 * mode, keeping the first error in status and skipping the rest.
 *
 * \param[in,out] b the builder running the pass.
 * \param[in] byte the next field byte.
 */
void r2s_tx_builder_byte(r2s_tx_builder_t *b, uint8_t byte);

/// Feeds len bytes to the builder, in order.
/**
 * Counts len in measure mode without reading the bytes; writes them in emit
 * mode, keeping the first error in status and skipping the rest. A NULL
 * data with a nonzero len is a caller bug and reports R2S_ERR_BOUNDS.
 *
 * \param[in,out] b the builder running the pass.
 * \param[in] data the field bytes, read only in emit mode.
 * \param[in] len how many bytes data holds.
 */
void r2s_tx_builder_bytes(r2s_tx_builder_t *b, const uint8_t *data, uint16_t len);

/// Feeds value to the builder little-endian.
/**
 * \param[in,out] b the builder running the pass.
 * \param[in] value the 16-bit field.
 */
void r2s_tx_builder_u16(r2s_tx_builder_t *b, uint16_t value);

/// Feeds value to the builder little-endian.
/**
 * \param[in,out] b the builder running the pass.
 * \param[in] value the 32-bit field.
 */
void r2s_tx_builder_u32(r2s_tx_builder_t *b, uint32_t value);

/// Feeds value to the builder as an unsigned LEB128 varint.
/**
 * \param[in,out] b the builder running the pass.
 * \param[in] value the field, at most R2S_VARINT_MAX.
 */
void r2s_tx_builder_varint(r2s_tx_builder_t *b, uint16_t value);

/// Feeds a string to the builder as its length varint and its bytes.
/**
 * \param[in,out] b the builder running the pass.
 * \param[in] text the string bytes, read only in emit mode.
 * \param[in] len how many bytes text holds.
 */
void r2s_tx_builder_string(r2s_tx_builder_t *b, const char *text, uint16_t len);

/// How many bytes the builder counted or fed.
/**
 * The measure pass length the sender reserves with r2s_tx_begin().
 *
 * \param[in] b the builder that ran the pass.
 * \return The bytes counted or fed so far.
 */
uint32_t r2s_tx_builder_len(const r2s_tx_builder_t *b);

/// Closes whatever is on the line with one delimiter.
/**
 * Writes a single `0x00` and nothing else, so bytes left on the line, a boot
 * log or a partial frame, are cut off before the next frame starts (FRM-14).
 * Two consecutive delimiters carry an empty frame, which every receiver
 * ignores without counting it.
 *
 * \return R2S_OK, R2S_ERR_BOUNDS writing nothing when a frame is active, or
 * R2S_ERR_TX_BUSY writing nothing when the port cannot take the byte now.
 * \pre No frame is active: a delimiter inside one would cut it short.
 */
r2s_status_t r2s_tx_flush_line(void);

#ifdef R2S_TESTING
/// Resets the transmitter for host test builds.
/**
 * The same reset, as r2s_test_reset() calls it.
 */
void r2s_tx_test_reset(void);

/// Takes the unexpected frame-end count for host test builds.
/**
 * Every r2s_tx_end() that returns non-OK raises the count, so the suite
 * fails when a sender ends a frame it did not feed exactly. A test that
 * ends a frame short on purpose takes the count it caused.
 *
 * \return How many r2s_tx_end() calls returned non-OK, clearing the count.
 */
uint16_t r2s_tx_test_take_end_failures(void);
#endif

#ifdef __cplusplus
}
#endif

#endif

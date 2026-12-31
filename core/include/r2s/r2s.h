// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* ros2serial core: the public API every firmware includes. */
#ifndef R2S_H
#define R2S_H

#include <stdint.h>

#include "r2s/r2s_arch.h"
#include "r2s/r2s_rx.h"

/// The wire protocol version (spec/protocol.md, GEN-2).
/**
 * A change on the wire that an older peer cannot handle bumps it.
 */
#define R2S_PROTOCOL_VERSION 5

/// What every core call returns: 0 for success, a negative error code.
typedef int8_t r2s_status_t;

/// Success.
#define R2S_OK 0
/// The link is not connected.
#define R2S_ERR_NOT_CONNECTED (-1)
/// A bound the call would exceed.
#define R2S_ERR_BOUNDS (-2)
/// Not enough TX space; nothing was written.
#define R2S_ERR_TX_BUSY (-3)
/// The host refused the topic the call names.
#define R2S_ERR_TOPIC_REJECTED (-4)
/// The firmware never registered what the call names.
#define R2S_ERR_NOT_REGISTERED (-5)

/* Publish contract: a message passed to a publish call must not change
 * until the call returns. The core reads it twice, once to measure and once
 * to stream. One that grows, shrinks or breaks its bound between the passes
 * fails with R2S_ERR_BOUNDS. The bytes already streamed stay on the wire, cut
 * off by a delimiter and without a CRC, so the receiver drops them as a
 * damaged frame. The topic's sequence number holds, so the next publish on
 * the topic carries it. */

/// Marks a result the caller must use.
/**
 * [[nodiscard]] where the language has it, the GNU warn_unused_result
 * attribute elsewhere, so an unchecked send fails the -Werror build on
 * every toolchain, including the C++11 board compiler. A caller that
 * ignores a result names it, since the GNU attribute reads a (void)
 * cast as another discard.
 */
#if defined(__cplusplus) && __cplusplus >= 201703L
#define R2S_NODISCARD [[nodiscard]]
#elif defined(__GNUC__)
#define R2S_NODISCARD __attribute__((warn_unused_result))
#else
#define R2S_NODISCARD
#endif

/* Interrupt contract: r2s_rx_push() is the only call that runs in an
 * interrupt, and only with R2S_WITH_RX_RING, fed from the UART receive
 * interrupt. Every other call runs in thread context, next to
 * r2s_spin_some(): never call one from an interrupt, since it can
 * interleave with the thread-context call it preempts. */

#ifdef __cplusplus
extern "C" {
#endif

/// Starts the session.
/**
 * Clears the session token, sends HELLO and enters ANNOUNCING (SES-1,
 * SES-10). A single `0x00` goes out ahead of that HELLO, so bytes a loader
 * left on the line do not prefix it (FRM-14); later HELLOs carry none. The
 * table set by r2s_session_configure() or r2s_session_configure_ram() stays;
 * without one the node announces itself nameless with no topics.
 */
void r2s_init(void);

/// Pulls bytes, answers the host, sends heartbeats and watches the link.
/**
 * Up to R2S_SPIN_MAX_FRAMES frames per call and R2S_SPIN_MAX_TX frames sent,
 * then the timers. Frames past the transmit budget stay queued for later
 * spins. Returns at once while a user callback runs: the framer still holds
 * the frame being dispatched, so a nested poll would redeliver it.
 */
void r2s_spin_some(void);

/// Enters a user callback.
/**
 * The dispatch calls it around every handler it invokes, so a spin
 * from inside a callback refuses instead of re-entering the core.
 * Calls nest: each enter needs its own exit, and callbacks must return
 * normally rather than throwing, so an exit is never skipped. The depth
 * saturates at 255 instead of wrapping, so excess enters keep refusing
 * spins instead of reading idle.
 */
void r2s_dispatch_enter(void);

/// Leaves a user callback.
/**
 * Clears one level of the entered depth, so the next spin serves again.
 * An exit with no enter is ignored, so a missed enter cannot wedge the
 * link.
 */
void r2s_dispatch_exit(void);

/// True while a user callback runs on this link.
/**
 * The dispatches enter it around every handler they invoke.
 *
 * \return Nonzero while the entered depth is not zero.
 */
uint8_t r2s_in_dispatch(void);

/// Nonzero while the handshake completed and user traffic may flow.
/**
 * \return Nonzero when connected, 0 otherwise.
 */
uint8_t r2s_connected(void);

#ifdef R2S_WITH_LOG
// Flash-string diagnostics on the log channel (spec/protocol.md, section
// 7.3): one function family per level, one function per value type, so no
// target needs varargs or a format string. Each call sends one frame, or
// drops the line when it does not fit or the transmitter is busy.

// Debug lines (level 10): a plain line, one per value type, and a RAM-text
// line. The value travels in the kind LOG-3 names for its type.
/// Sends a debug line.
/**
 * One frame at level 10, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the flash string naming the line.
 */
void r2s_log_debug(r2s_fstr_t text);
/// Sends a debug line with an unsigned 16-bit value.
/**
 * One frame at level 10, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_debug_u16(r2s_fstr_t text, uint16_t v);
/// Sends a debug line with a signed 16-bit value.
/**
 * One frame at level 10, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_debug_i16(r2s_fstr_t text, int16_t v);
/// Sends a debug line with an unsigned 32-bit value.
/**
 * One frame at level 10, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_debug_u32(r2s_fstr_t text, uint32_t v);
/// Sends a debug line with a signed 32-bit value.
/**
 * One frame at level 10, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_debug_i32(r2s_fstr_t text, int32_t v);
/// Sends a debug line with a 32-bit float value.
/**
 * One frame at level 10, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for f32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_debug_f32(r2s_fstr_t text, float v);
/// Sends a debug line with RAM text.
/**
 * One frame at level 10, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the RAM string naming the line.
 */
void r2s_log_debug_ram(const char *text);

// Info lines (level 20), same shapes as debug.
/// Sends an info line.
/**
 * One frame at level 20, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the flash string naming the line.
 */
void r2s_log_info(r2s_fstr_t text);
/// Sends an info line with an unsigned 16-bit value.
/**
 * One frame at level 20, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_info_u16(r2s_fstr_t text, uint16_t v);
/// Sends an info line with a signed 16-bit value.
/**
 * One frame at level 20, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_info_i16(r2s_fstr_t text, int16_t v);
/// Sends an info line with an unsigned 32-bit value.
/**
 * One frame at level 20, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_info_u32(r2s_fstr_t text, uint32_t v);
/// Sends an info line with a signed 32-bit value.
/**
 * One frame at level 20, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_info_i32(r2s_fstr_t text, int32_t v);
/// Sends an info line with a 32-bit float value.
/**
 * One frame at level 20, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for f32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_info_f32(r2s_fstr_t text, float v);
/// Sends an info line with RAM text.
/**
 * One frame at level 20, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the RAM string naming the line.
 */
void r2s_log_info_ram(const char *text);

// Warn lines (level 30), same shapes as debug.
/// Sends a warn line.
/**
 * One frame at level 30, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the flash string naming the line.
 */
void r2s_log_warn(r2s_fstr_t text);
/// Sends a warn line with an unsigned 16-bit value.
/**
 * One frame at level 30, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_warn_u16(r2s_fstr_t text, uint16_t v);
/// Sends a warn line with a signed 16-bit value.
/**
 * One frame at level 30, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_warn_i16(r2s_fstr_t text, int16_t v);
/// Sends a warn line with an unsigned 32-bit value.
/**
 * One frame at level 30, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_warn_u32(r2s_fstr_t text, uint32_t v);
/// Sends a warn line with a signed 32-bit value.
/**
 * One frame at level 30, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_warn_i32(r2s_fstr_t text, int32_t v);
/// Sends a warn line with a 32-bit float value.
/**
 * One frame at level 30, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for f32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_warn_f32(r2s_fstr_t text, float v);
/// Sends a warn line with RAM text.
/**
 * One frame at level 30, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the RAM string naming the line.
 */
void r2s_log_warn_ram(const char *text);

// Error lines (level 40), same shapes as debug.
/// Sends an error line.
/**
 * One frame at level 40, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the flash string naming the line.
 */
void r2s_log_error(r2s_fstr_t text);
/// Sends an error line with an unsigned 16-bit value.
/**
 * One frame at level 40, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_error_u16(r2s_fstr_t text, uint16_t v);
/// Sends an error line with a signed 16-bit value.
/**
 * One frame at level 40, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_error_i16(r2s_fstr_t text, int16_t v);
/// Sends an error line with an unsigned 32-bit value.
/**
 * One frame at level 40, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_error_u32(r2s_fstr_t text, uint32_t v);
/// Sends an error line with a signed 32-bit value.
/**
 * One frame at level 40, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_error_i32(r2s_fstr_t text, int32_t v);
/// Sends an error line with a 32-bit float value.
/**
 * One frame at level 40, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for f32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_error_f32(r2s_fstr_t text, float v);
/// Sends an error line with RAM text.
/**
 * One frame at level 40, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the RAM string naming the line.
 */
void r2s_log_error_ram(const char *text);

// Fatal lines (level 50), same shapes as debug.
/// Sends a fatal line.
/**
 * One frame at level 50, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the flash string naming the line.
 */
void r2s_log_fatal(r2s_fstr_t text);
/// Sends a fatal line with an unsigned 16-bit value.
/**
 * One frame at level 50, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_fatal_u16(r2s_fstr_t text, uint16_t v);
/// Sends a fatal line with a signed 16-bit value.
/**
 * One frame at level 50, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i16.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_fatal_i16(r2s_fstr_t text, int16_t v);
/// Sends a fatal line with an unsigned 32-bit value.
/**
 * One frame at level 50, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for u32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_fatal_u32(r2s_fstr_t text, uint32_t v);
/// Sends a fatal line with a signed 32-bit value.
/**
 * One frame at level 50, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for i32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_fatal_i32(r2s_fstr_t text, int32_t v);
/// Sends a fatal line with a 32-bit float value.
/**
 * One frame at level 50, or a dropped line when it does not fit or the
 * transmitter is busy. The value travels in the LOG-3 kind for f32.
 *
 * \param[in] text the flash string naming the line.
 * \param[in] v the value to log.
 */
void r2s_log_fatal_f32(r2s_fstr_t text, float v);
/// Sends a fatal line with RAM text.
/**
 * One frame at level 50, or a dropped line when it does not fit or the
 * transmitter is busy.
 *
 * \param[in] text the RAM string naming the line.
 */
void r2s_log_fatal_ram(const char *text);

// The literal forms: they wrap the text so it stays in flash on AVR. Other
// value types call the function with R2S_FSTR(lit) directly.
/// Logs a debug line from a literal.
/**
 * \param[in] lit the literal naming the line.
 */
#define R2S_LOG_DEBUG(lit) r2s_log_debug(R2S_FSTR(lit))
/// Logs a debug line with an unsigned 16-bit value, from a literal.
/**
 * \param[in] lit the literal naming the line.
 * \param[in] v the value to log.
 */
#define R2S_LOG_DEBUG_U16(lit, v) r2s_log_debug_u16(R2S_FSTR(lit), (v))
/// Logs an info line from a literal.
/**
 * \param[in] lit the literal naming the line.
 */
#define R2S_LOG_INFO(lit) r2s_log_info(R2S_FSTR(lit))
/// Logs an info line with an unsigned 16-bit value, from a literal.
/**
 * \param[in] lit the literal naming the line.
 * \param[in] v the value to log.
 */
#define R2S_LOG_INFO_U16(lit, v) r2s_log_info_u16(R2S_FSTR(lit), (v))
/// Logs a warn line from a literal.
/**
 * \param[in] lit the literal naming the line.
 */
#define R2S_LOG_WARN(lit) r2s_log_warn(R2S_FSTR(lit))
/// Logs a warn line with an unsigned 16-bit value, from a literal.
/**
 * \param[in] lit the literal naming the line.
 * \param[in] v the value to log.
 */
#define R2S_LOG_WARN_U16(lit, v) r2s_log_warn_u16(R2S_FSTR(lit), (v))
/// Logs an error line from a literal.
/**
 * \param[in] lit the literal naming the line.
 */
#define R2S_LOG_ERROR(lit) r2s_log_error(R2S_FSTR(lit))
/// Logs an error line with an unsigned 16-bit value, from a literal.
/**
 * \param[in] lit the literal naming the line.
 * \param[in] v the value to log.
 */
#define R2S_LOG_ERROR_U16(lit, v) r2s_log_error_u16(R2S_FSTR(lit), (v))
/// Logs a fatal line from a literal.
/**
 * \param[in] lit the literal naming the line.
 */
#define R2S_LOG_FATAL(lit) r2s_log_fatal(R2S_FSTR(lit))
/// Logs a fatal line with an unsigned 16-bit value, from a literal.
/**
 * \param[in] lit the literal naming the line.
 * \param[in] v the value to log.
 */
#define R2S_LOG_FATAL_U16(lit, v) r2s_log_fatal_u16(R2S_FSTR(lit), (v))

/// Restarts the log seq on every handshake.
/**
 * The session calls this, so the log seq restarts with it ([FRM-4]);
 * firmware never calls it.
 */
void r2s_log_note_connected(void);
#else
// Without R2S_WITH_LOG the literal forms compile out, so one firmware builds
// for tiers with and without logging. The sizeof mentions keep logged values
// used without emitting anything; the + 0 on the value keeps bit-fields
// usable. Literals stay plain, so clang does not see an array decay.
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 */
#define R2S_LOG_DEBUG(lit) ((void)sizeof(lit))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 * \param[in] v the value, kept used without emitting anything.
 */
#define R2S_LOG_DEBUG_U16(lit, v) ((void)sizeof(lit), (void)sizeof((v) + 0))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 */
#define R2S_LOG_INFO(lit) ((void)sizeof(lit))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 * \param[in] v the value, kept used without emitting anything.
 */
#define R2S_LOG_INFO_U16(lit, v) ((void)sizeof(lit), (void)sizeof((v) + 0))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 */
#define R2S_LOG_WARN(lit) ((void)sizeof(lit))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 * \param[in] v the value, kept used without emitting anything.
 */
#define R2S_LOG_WARN_U16(lit, v) ((void)sizeof(lit), (void)sizeof((v) + 0))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 */
#define R2S_LOG_ERROR(lit) ((void)sizeof(lit))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 * \param[in] v the value, kept used without emitting anything.
 */
#define R2S_LOG_ERROR_U16(lit, v) ((void)sizeof(lit), (void)sizeof((v) + 0))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 */
#define R2S_LOG_FATAL(lit) ((void)sizeof(lit))
/// Compiles out without R2S_WITH_LOG.
/**
 * \param[in] lit the literal, kept used without emitting anything.
 * \param[in] v the value, kept used without emitting anything.
 */
#define R2S_LOG_FATAL_U16(lit, v) ((void)sizeof(lit), (void)sizeof((v) + 0))
#endif

#ifdef R2S_WITH_TIME
#include "r2s/r2s_time.h"

/// The MCU's ROS time.
/**
 * The correction's anchor plus the ticks since it (spec/protocol.md,
 * section 7.2).
 *
 * \return The current ROS time, or {0, 0} while no correction anchors the
 * clock.
 */
r2s_time_t r2s_now(void);

/// Nonzero while a correction anchors the clock.
/**
 * \return Nonzero when time is synced, 0 otherwise.
 */
uint8_t r2s_time_synced(void);
#endif

#ifdef R2S_TESTING
/// Returns every core module to its state after power-up.
/**
 * Host test builds only, so each test starts from the same place.
 */
void r2s_test_reset(void);
/// Resets the dispatch depth for host test builds.
/**
 * The same reset, as r2s_test_reset() calls it.
 */
void r2s_dispatch_test_reset(void);
#endif

#if defined(R2S_WITH_LOG) && defined(R2S_TESTING)
/// Resets the log channel for host test builds.
/**
 * The same reset, as r2s_test_reset() calls it.
 */
void r2s_log_test_reset(void);
#endif

#ifdef __cplusplus
}
#endif

#endif

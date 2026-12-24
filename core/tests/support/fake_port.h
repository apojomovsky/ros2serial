// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The scriptable fake port the core's tests link instead of a real one. It
 * implements r2s_port_* from r2s/r2s_port.h; these controls drive it. */
#ifndef R2S_TEST_FAKE_PORT_H
#define R2S_TEST_FAKE_PORT_H

#include <stdint.h>

/* Bytes queued and not yet read, and bytes captured, at any one time. */
#ifndef FAKE_PORT_CAPACITY
#define FAKE_PORT_CAPACITY 4096u
#endif

/* Empties RX and TX, sets every link's tick to the base tick and tx_free
 * to 0xFFFF (blocking allowed). Called before every test. */
void fake_port_reset(void);

/* The tick fake_port_reset() installs on every link: R2S_FAKE_TICK_BASE
 * when set, else the build's FAKE_PORT_BASE_TICK (0 unless the build
 * names one). Running the suite with a base just below the 32-bit wrap
 * crosses the wrap in every timer the tests drive past it, so an
 * absolute tick comparison fails there instead of shipping. */
uint32_t fake_port_base_tick(void);

/* Queues bytes for r2s_port_read(); queuing past the capacity fails the test. */
void fake_port_queue_rx(const uint8_t *data, uint16_t len);
void fake_port_queue_rx_hex(const char *hex);
uint16_t fake_port_rx_pending(void);

/* The same queue controls for one link's r2s_port_read_link(). The plain
 * functions above use link 0; every link is below R2S_MAX_LINKS. */
void fake_port_queue_rx_link(uint8_t link, const uint8_t *data, uint16_t len);
uint16_t fake_port_rx_pending_link(uint8_t link);

/* Everything written so far, and the same split at each 0x00 delimiter into
 * encoded frames (still rCOBS-encoded, without the delimiter); an unterminated
 * tail is not a frame. Clearing starts a new capture. */
const uint8_t * fake_port_tx(uint16_t *len);
void fake_port_tx_clear(void);
uint16_t fake_port_tx_len(void);
uint16_t fake_port_tx_frame_count(void);
const uint8_t * fake_port_tx_frame(uint16_t index, uint16_t *len);

/* How many r2s_port_write() calls the core made since the reset or the last
 * fake_port_tx_clear(), and the longest of them. A core that writes in chunks
 * shows a longest call of its chunk size. */
uint16_t fake_port_tx_write_calls(void);
uint16_t fake_port_tx_write_max(void);

/* How many r2s_port_read() calls the core made since the reset, and the
 * longest of them. A core that reads in chunks shows few calls of its chunk
 * size, where a byte-at-a-time reader shows one call per byte. */
uint16_t fake_port_rx_read_calls(void);
uint16_t fake_port_rx_read_max(void);

/* r2s_port_tick() returns the set value; advance adds to it, wrapping. */
void fake_port_set_tick(uint32_t tick);
void fake_port_advance(uint32_t ticks);

/* The same tick control for one link's r2s_port_tick_link(). The plain
 * functions above use link 0; every link is below R2S_MAX_LINKS. */
void fake_port_set_tick_link(uint8_t link, uint32_t tick);

/* r2s_port_tx_free() returns this, reduced by each write; 0xFFFF never shrinks.
 * A write longer than the reported space is an overrun: it leaves no space, and
 * tearDown fails the test unless the test took the count itself. */
void fake_port_set_tx_free(uint16_t free_bytes);
/* Calls hook once from the next r2s_port_tx_free(), then forgets it. A test
 * arms it to mutate the message between a publish's measure and stream
 * passes, which is the only core call between the two passes. The hook never
 * fires twice, and reset clears an unfired one. */
void fake_port_once_on_tx_free(void (*hook)(void));
uint16_t fake_port_take_overruns(void);

/* Reports a misuse of the fake (a full queue, bad hex). The Unity build fails
 * the current test; a build without Unity (libr2s_host, T3) provides its own. */
void fake_port_fail(const char *message);

#endif

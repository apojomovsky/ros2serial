// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Arduino port glue: the core's port contract over a Stream, default Serial.
 * The sketch never names these; node.begin() selects the stream (V7). */
#include <Arduino.h>

#include "r2s/r2s_port.h"

#include "r2s_arduino_port.h"

/* The framer asks for one byte at a time, and on the ESP32 each available()
 * and read() takes the UART driver lock, so one frame costs a locked call
 * per byte. A small buffer refilled with one readBytes() serves those
 * one-byte reads. Only the ESP32 enables it, where the calls measure slow;
 * another 32-bit core opts in with R2S_ARDUINO_RX_BUFFERED, and AVR keeps
 * the byte path so its flash and RAM stay as they were. */
#ifndef R2S_ARDUINO_RX_BUFFERED
#define R2S_ARDUINO_RX_BUFFERED 0
#endif
#if (defined(ARDUINO_ARCH_ESP32) || R2S_ARDUINO_RX_BUFFERED) && \
  !defined(__AVR__)
#define R2S_ARDUINO_RX_BUFFERED_ON 1
#else
#define R2S_ARDUINO_RX_BUFFERED_ON 0
#endif

#if R2S_ARDUINO_RX_BUFFERED_ON
#ifndef R2S_ARDUINO_RX_CHUNK
#define R2S_ARDUINO_RX_CHUNK 64
#endif
#if R2S_ARDUINO_RX_CHUNK < 1 || R2S_ARDUINO_RX_CHUNK > 255
#error "R2S_ARDUINO_RX_CHUNK is a byte count from 1 to 255"
#endif
#endif

namespace
{
// Selected stream, null until attached; the accessors then serve Serial, so
// a sketch that never selects still talks on the default port.
Stream *s_selected;
// A short Stream::write drops the frame's tail, delimiter included. The
// next write then starts with a delimiter, so the cut frame ends where it
// was cut instead of gluing to the next frame.
bool s_short_write = false;

#if R2S_ARDUINO_RX_BUFFERED_ON
// Bytes read ahead from the stream, served before the next refill.
uint8_t s_rx[R2S_ARDUINO_RX_CHUNK];
uint16_t s_rx_len;
uint16_t s_rx_pos;
#endif

Stream & selected(void)
{
  if (s_selected != nullptr) {
    return *s_selected;
  }
  return Serial;
}

#if R2S_ARDUINO_RX_BUFFERED_ON
void drop_buffered(void)
{
  s_rx_len = 0u;
  s_rx_pos = 0u;
}
#endif
} // namespace

namespace r2s
{
namespace detail
{
void arduino_port_attach(Stream & port)
{
  s_selected = &port;
#if R2S_ARDUINO_RX_BUFFERED_ON
  // A new stream starts with an empty buffer, so no byte read ahead
  // from the old one leaks into it.
  drop_buffered();
#endif
}
} // namespace detail
} // namespace r2s

uint16_t r2s_port_read(uint8_t *buf, uint16_t max)
{
#if R2S_ARDUINO_RX_BUFFERED_ON
  uint16_t count = 0u;

  /* The refill asks only for the count available() just reported, so
   * readBytes() never waits out its timeout; a short or empty refill
   * ends the read instead of blocking. */
  while (count < max) {
    if (s_rx_pos == s_rx_len) {
      Stream & port = selected();
      int avail = port.available();

      if (avail <= 0) {
        break;
      }
      if (avail > R2S_ARDUINO_RX_CHUNK) {
        avail = R2S_ARDUINO_RX_CHUNK;
      }
      s_rx_len = (uint16_t)port.readBytes(s_rx, (size_t)avail);
      s_rx_pos = 0u;
      if (s_rx_len == 0u) {
        break;
      }
    }
    buf[count] = s_rx[s_rx_pos];
    s_rx_pos++;
    count++;
  }
  return count;
#else
  Stream & port = selected();
  uint16_t count = 0u;

  while (count < max && port.available() > 0) {
    buf[count] = (uint8_t)port.read();
    count++;
  }
  return count;
#endif
}

#ifdef R2S_TEST_TX_CAP
/* Test-only saturation budget: at most R2S_TEST_TX_CAP bytes leave the port
 * per tick, so a publish past the budget fails with TX_BUSY instead of
 * blocking. Disarmed while the cap holds 0xFFFF, which is the default. */
static uint16_t s_tx_cap = 0xFFFFu;
static uint16_t s_tx_left = 0xFFFFu;
static uint32_t s_tx_tick;

/* Arms the test-only budget: cap bytes per tick, 0xFFFF to disarm back to
 * the blocking report. Declared by test code only, never by the shipped
 * port header, so the public API stays what it was. */
extern "C" void r2s_test_set_tx_cap(uint16_t cap)
{
  s_tx_cap = cap;
  s_tx_left = cap;
  s_tx_tick = r2s_port_tick();
}
#endif

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
#ifdef R2S_TEST_TX_CAP
  /* Spend the budget the last tx_free report promised; the floor keeps
   * a short write from wrapping the count. */
  if (s_tx_left >= len) {
    s_tx_left = (uint16_t)(s_tx_left - len);
  } else {
    s_tx_left = 0u;
  }
#endif
  if (s_short_write) {
    /* The delimiter ends the cut frame; a short write of the delimiter
     * itself keeps the flag, so the next write retries it. */
    uint8_t delim = 0u;

    if (selected().write(&delim, 1u) == 1u) {
      s_short_write = false;
    }
  }
  if (selected().write(buf, (size_t)len) < (size_t)len) {
    s_short_write = true;
  }
}

/* Serial.write blocks for space, so the port never refuses a byte: it reports
 * 0xFFFF, and the Uno ring (16 bytes) never has to hold a whole frame. */
uint16_t r2s_port_tx_free(void)
{
#ifdef R2S_TEST_TX_CAP
  uint32_t now;

  if (s_tx_cap == 0xFFFFu) {
    return 0xFFFFu;
  }
  /* The budget refills when the tick moves, so one tick's flood cannot
   * borrow the next tick's bytes. */
  now = r2s_port_tick();
  if (now != s_tx_tick) {
    s_tx_tick = now;
    s_tx_left = s_tx_cap;
  }
  return s_tx_left;
#else
  return 0xFFFFu;
#endif
}

/* millis() is a 32-bit millisecond counter on AVR and on ESP32, so the tick
 * already wraps at 2^32 as the core reads it. micros() wraps at 2^32 us, which
 * is 71.6 minutes, and every now - then check would then see a huge interval. */
uint32_t r2s_port_tick(void)
{
  return (uint32_t)millis();
}

#ifdef R2S_TESTING
void r2s_arduino_port_test_reset(void)
{
  s_selected = nullptr;
  s_short_write = false;
#if R2S_ARDUINO_RX_BUFFERED_ON
  drop_buffered();
#endif
#ifdef R2S_TEST_TX_CAP
  s_tx_cap = 0xFFFFu;
  s_tx_left = 0xFFFFu;
  s_tx_tick = 0u;
#endif
}
#endif

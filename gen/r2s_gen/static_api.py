# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The static C++ header the bundle ships: the checked-in file's text.

The header carries no bundle facts itself: the sketch's translation unit
reads the message traits from the bundled message headers and the topic
table from the sketch header's own expansion, so every distro shares these
bytes and only the banner names the bundle.
"""

TEXT = (
    """\
#ifndef R2S_STATIC_HPP
#define R2S_STATIC_HPP

#ifdef R2S_RUNTIME_HPP
#error \\
"""
    '  "include either ros2serial.hpp (static list) or '
    'r2s/runtime.hpp (runtime registration), never both"\n'
    """\
#endif

#ifndef R2S_TOPICS
#error "include <ros2serial.h> with an R2S_TOPICS list instead of this header directly"
#endif

#include <stddef.h>
#include <stdint.h>

#include "r2s/r2s.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_topics.h"
#include "r2s/r2s_tx.h"

#ifdef ARDUINO
#include "r2s_arduino_port.h"
#endif

namespace r2s
{
/* A name the caller keeps alive past the declaration: every declaration
 * keeps its names by reference and re-reads them at every announce, so
 * the bytes must outlive the declaring object. A literal or a static
 * array binds directly; any other pointer needs this wrapper, which
 * records that static lifetime at the call site. This definition twins
 * the one in r2s/dispatch.hpp, which the bundle does not ship, behind
 * the same guard, so a unit that includes both declares it once. */
#ifndef R2S_STATIC_NAME_DECLARED
#define R2S_STATIC_NAME_DECLARED
struct static_name
{
  /* Remembers a name with static storage; the name is kept by
   * reference. */
  explicit constexpr static_name(const char * name)
  : value(name)
  {
  }

  /* The announced name, kept by reference. */
  const char * value;
};
#endif

/* What every message type must provide: the descriptor table that encodes
 * and decodes it, its index in that table, its type name and the first
 * eight bytes of its type hash. The bundled message headers specialize
 * this template. */
template<typename T>
struct msg_traits;

namespace detail
{
/* One publish path: measures the payload, reserves its wire form, then
 * streams it, so a failed publish writes nothing. */
static inline r2s_status_t publish_one(
  uint8_t topic_id, const void *msg, const r2s_codec_table_t *table,
  uint16_t type)
{
  r2s_codec_out_t out = {NULL, 0u, 0u, 0u};
  uint8_t index = r2s_session_find_topic(topic_id);
  uint8_t narrow;
  uint8_t field = 0xFFu;
  uint8_t seq;
  int8_t rc;

  if (r2s_connected() == 0u) {
    r2s_error_note(R2S_ERROR_NOT_CONNECTED, topic_id, 0xFFu, 1u);
    return R2S_ERR_NOT_CONNECTED;
  }
  if (index == 0xFFu) {
    return R2S_ERR_NOT_REGISTERED;
  }
  if (r2s_session_topic_status(index) != 0u) {
    return R2S_ERR_TOPIC_REJECTED;
  }
  narrow = (uint8_t)(r2s_session_topic_flags(index) & 0x02u);
  rc = r2s_codec_encode(table, type, msg, narrow, &out, &field);
  /* GCOVR_EXCL_START: the static battery message is 4 fixed bytes and
   * always encodes. */
  if (rc != R2S_OK) {
    return rc;
  }
  /* GCOVR_EXCL_STOP */
  seq = r2s_session_tx_seq(index);
  rc = r2s_tx_begin(topic_id, seq, out.len);
  if (rc != R2S_OK) {
    /* GCOVR_EXCL_START: tx_begin fails non-busy only for payloads past the
     * wire bound; every message this layer publishes fits with margin.
     * The busy arm is tested by the without_space test. */
    if (rc == R2S_ERR_TX_BUSY) {
      r2s_error_note(R2S_ERROR_TX_BUSY, topic_id, 0xFFu, 1u);
    }
    /* GCOVR_EXCL_STOP */
    return rc;
  }
  r2s_session_advance_tx_seq(index);
  out.to_tx = 1u;
  out.len = 0u;
  (void)r2s_codec_encode(table, type, msg, narrow, &out, &field);
  (void)r2s_tx_end();
  return R2S_OK;
}
} // namespace detail

/* The static classes live in their own inline namespace: the Arduino
 * library compiles runtime.cpp beside every sketch, so the two Nodes keep
 * distinct mangled names and link side by side. */
inline namespace static_api
{
/* The firmware's node: it names the session and owns the topics the list
 * declares. One node per firmware, since the core has one session. The
 * name is kept by reference and re-read at every announce. */
class Node
{
public:
  /* Names the node the session announces. A literal or a static array
   * binds directly; any other pointer needs an r2s::static_name, so a
   * name built in a shorter-lived buffer is refused instead of dangling
   * across reconnects.
   *
   * N is the size of the name array, including its terminator. */
  template<size_t N>
  explicit Node(const char (& name)[N])
  : Node(static_name(name))
  {
  }
  /* Names the node the session announces from a static pointer: the
   * escape hatch for a name the caller keeps alive another way. */
  explicit Node(static_name name)
  : m_name(name.value), m_bound(false), m_error(false)
  {
  }
  /* Any other name form names nothing: this overload refuses the call,
   * so only a literal, a static array or an r2s::static_name announces.
   * It is a template because a plain pointer overload would also catch
   * literals. */
  template<typename T>
  Node(T name) = delete;

  /* Starts the port at baud. On a board the port glue also takes the
   * stream, so the core reads it; elsewhere the port is started and
   * nothing else. The port type must offer begin(unsigned long), as
   * every Arduino stream does. The session starts on the first spin,
   * when the node binds the static topic table. */
  template<typename PortT> void begin(PortT & port, unsigned long baud)
  {
#ifdef ARDUINO
    detail::arduino_port_begin(port, baud);
#else
    port.begin(baud);
#endif
  }

  /* Binds the static topic table on the first call, then serves the link
   * and dispatches user frames. A configure failure sets the registration
   * error and leaves the node unconnected, which connected() reports. */
  void spin_some()
  {
    if (!m_bound) {
      m_bound = true;
      if (r2s_session_configure(m_name, r2s_topics, R2S_TOPIC_COUNT) != R2S_OK) {
        m_error = true;
        return;
      }
      r2s_init();
    }
    r2s_spin_some();
  }

  /* True while the handshake completed and user traffic may flow. */
  bool connected() const
  {
    return r2s_connected() != 0u;
  }

  /* True when the session bind refused the static table: a null or an
   * oversize node name, or a table the core rejects. */
  bool registration_error() const
  {
    return m_error;
  }

  /* Milliseconds since boot, taken from the port tick. */
  uint32_t now() const
  {
    uint32_t tick = r2s_port_tick();

    if (R2S_TICK_HZ == 1000u) {
      return tick;
    }
    return (tick / (uint32_t)R2S_TICK_HZ) * 1000u +
           (((tick % (uint32_t)R2S_TICK_HZ) * 1000u) / (uint32_t)R2S_TICK_HZ);
  }

private:
  Node(const Node &);
  Node & operator=(const Node &);

  const char *m_name;
  bool m_bound;
  bool m_error;
};

/* Publishes messages of one type on one topic. The row expands to the
 * object with its topic id, so the sketch names the type and the object
 * and never the table. One object owns its topic id, so copies and
 * moves would share it: both are deleted. */
template<typename T>
class Publisher
{
public:
  /* Holds the topic id the row resolves; the table and the index come
   * from the message trait when the sketch publishes. */
  explicit Publisher(uint8_t topic_id)
  : m_topic_id(topic_id)
  {
  }

  /// No copies: one object owns its topic id.
  Publisher(const Publisher &) = delete;
  /// No copies: one object owns its topic id.
  Publisher & operator=(const Publisher &) = delete;
  /// No moves: one object owns its topic id.
  Publisher(Publisher &&) = delete;
  /// No moves: one object owns its topic id.
  Publisher & operator=(Publisher &&) = delete;

  /* Sends the message on the wire. Fails with the not-connected error
   * while the session announces, with the not-registered error when the
   * bind never registered the topic, with the rejected error when the
   * host did not accept it, and with the bounds error when the
   * message does not fit; each failure sends nothing. */
  R2S_NODISCARD r2s_status_t publish(const T & msg)
  {
    return detail::publish_one(m_topic_id, &msg, msg_traits<T>::table(),
        msg_traits<T>::type_index());
  }

private:
  uint8_t m_topic_id;
};

/* Receives messages of one type on one topic. The object marks the
 * subscription the row declares: the generated dispatch decodes into the
 * shared receive buffer and calls the row's callback directly, so the
 * object holds no storage and no handler. It still owns its row, so
 * copies and moves would share it: both are deleted. */
template<typename T>
class Subscription
{
public:
  Subscription()
  {
  }

  /// No copies: one object marks one row.
  Subscription(const Subscription &) = delete;
  /// No copies: one object marks one row.
  Subscription & operator=(const Subscription &) = delete;
  /// No moves: one object marks one row.
  Subscription(Subscription &&) = delete;
  /// No moves: one object marks one row.
  Subscription & operator=(Subscription &&) = delete;
};
} // namespace static_api
} // namespace r2s

#endif
"""
)


def emit(banner: str):
    """Emit the header as the library ships it: its banner over the text."""
    return f'/* {banner} */\n' + TEXT

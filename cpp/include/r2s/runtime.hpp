// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* runtime: the ROS 2-named runtime API. Topics are registered while the
 * firmware runs, into the core's RAM topic table, so a sketch needs no
 * generated topic list. The core reaches the subscribers through one
 * dispatch hook this layer implements, and the core itself keeps no
 * function pointer. */
#ifndef R2S_RUNTIME_HPP
#define R2S_RUNTIME_HPP

#ifdef R2S_STATIC_HPP
#error \
  "include either r2s/runtime.hpp (runtime registration) or ros2serial.hpp (static list), never both"
#endif
#include <float.h>
#include <stddef.h>
#include <stdint.h>

/* The staged library's channel choice comes first, so the time helpers
 * below see the IDE route's uncommented line with no flag passed. */
#include "r2s/r2s_arch.h"

#include "r2s/r2s.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_topics.h"

/* The dispatch flag the handlers run under; apart so a channel header
 * reaches it without the message helpers below. */
#include "r2s/dispatch.hpp"

/* The rules every declaration registry shares; apart so each channel
 * admits through the same bound and claim. */
#include "r2s/registry.hpp"

#ifdef ARDUINO
#include "r2s_arduino_port.h"
#endif
/// Set when the build's double is 32 bits, so every topic travels narrow.
/**
 * The announced flags carry it (ENC-12, CTL-4).
 */
#if DBL_MANT_DIG == FLT_MANT_DIG
#define R2S_RUNTIME_NARROW_FLAG 0x02u
#else
/// Clear when the build's double is 64 bits; topics travel full width.
#define R2S_RUNTIME_NARROW_FLAG 0x00u
#endif

namespace builtin_interfaces
{
namespace msg
{
/// The stamp helper's return type; the message header completes it.
/**
 * Forward declared so this header stays free of the bundled C header:
 * the handwritten test fixture defines those C structs itself.
 */
struct Time;
} // namespace msg
} // namespace builtin_interfaces

#ifndef R2S_WITH_TIME
// The templates below name the stamp type by value, so the message header
// completes it here. With the channel, this header stays free of the
// bundled C header named above.
#if defined(__has_include)
#if __has_include(<builtin_interfaces/msg/time.hpp>)
/// Set when the bundled Time header is present for the templates below.
#define R2S_HAVE_TIME_HEADER 1
#endif
#endif
#ifdef R2S_HAVE_TIME_HEADER
#include <builtin_interfaces/msg/time.hpp>
#undef R2S_HAVE_TIME_HEADER
#else
namespace builtin_interfaces
{
namespace msg
{
/// The stamp shape when the type library stages no message header.
/**
 * A type library stages no bundled messages, so the stamp type falls back
 * to its shape here: calling the helpers still fails with the message
 * below, since the assertion fires first.
 */
struct Time
{
  int32_t sec;
  uint32_t nanosec;
};
} // namespace msg
} // namespace builtin_interfaces
#endif
#endif

namespace r2s
{
/// How the bridge serves a topic on the ROS graph.
/**
 * Best effort, keep-latest or reliable. The values are the CTL-4 flag
 * bits they announce, the same mapping the generator uses for the qos
 * names in r2s.yaml. The enumerators read SCREAMING_SNAKE_CASE, like
 * rclcpp_action and the C core.
 */
enum class QoS : uint8_t { BEST_EFFORT = 0x00u, KEEP_LATEST = 0x04u, RELIABLE = 0x08u };

template<typename T>
/// What every message type must provide.
/**
 * The descriptor table that encodes and decodes it, its index in that
 * table, its type name and the first eight bytes of its type hash. The
 * generated message headers specialize this template.
 *
 * \tparam T the message type being described.
 */
struct msg_traits;

namespace detail
{
template<typename T>
/// One subscriber's storage and callback, typed by the message it carries.
/**
 * \tparam T the message type this record carries.
 */
struct subscriber
{
  const r2s_codec_table_t *table;
  uint16_t type_index;
  T *storage;
  void (*callback)(const T &);
};

/// Decodes a payload into the subscriber's storage and calls its callback.
/**
 * The registry stores this per subscriber, so the dispatch stays typed
 * while the core sees only a plain function.
 *
 * \tparam T the message type this dispatch decodes.
 * \param[in,out] record the subscriber record to fill and read back.
 * \param[in] payload the frame bytes to decode.
 * \param[in] len how many bytes payload holds.
 * \param[in] narrow whether doubles travel 32-bit.
 * \param[in] topic which topic the frame arrived on.
 */
template<typename T>
void dispatch_subscriber(
  void *record, const uint8_t *payload, uint16_t len, uint8_t narrow,
  uint8_t topic)
{
  subscriber<T> *sub = static_cast<subscriber<T> *>(record);
  uint8_t field = 0xFFu;

  /* Each dispatch starts from a value-initialized slot: the same storage
   * serves every callback, so bytes a shorter message leaves alone would
   * otherwise carry the previous one. */
  *sub->storage = T();
  switch (r2s_codec_decode(sub->table, sub->type_index, payload, len, narrow, sub->storage,
        &field))
  {
    case R2S_OK:
      break;
      /* GCOVR_EXCL_START: fixed-size messages fail decode only as DECODE;
       * only a counted overflow is BOUNDS, impossible without a counted
       * field. The String arm stays tested by the bound-violation test. */
    case R2S_ERR_BOUNDS:
      r2s_error_note(R2S_ERROR_BOUND, topic, field, 1u);
      r2s_framer_count_refused();
      return;
      /* GCOVR_EXCL_STOP */
    default:
      r2s_framer_count_refused();
      return;
  }
  /* The flag covers the handler alone: the decode above reaches no user
   * code, so a spin or a blocking call it makes refuses. */
  {
    dispatch_guard guard;
    sub->callback(*sub->storage);
  }
}

/// Announces a publisher topic against the session.
/**
 * The registry's seam. The registry itself lives in runtime.cpp, so the
 * core stays free of C++ and of the callbacks this layer stores. The
 * default serves the topic best effort, as an unqualified r2s.yaml
 * entry does. The name is kept by reference and re-read at every
 * announce; the Publisher constructors enforce the lifetime.
 *
 * \param[in] owner the declaring node's address, compared by address only.
 * \param[in] topic what to announce, kept by reference.
 * \param[in] table the codec table of the message type.
 * \param[in] type_index the type index inside table.
 * \param[in] type_name the announced type name.
 * \param[in] type_hash the first eight bytes of the type hash.
 * \param[out] topic_id where the announced id lands.
 * \param[in] qos how the bridge serves the topic.
 * \return R2S_OK with the id stored, R2S_ERR_NOT_REGISTERED when the
 * owner is foreign, the table is closed or full, or a name is null.
 */
r2s_status_t register_publisher(
  const void *owner, const char *topic, const r2s_codec_table_t *table,
  uint16_t type_index, const char *type_name, const uint8_t *type_hash,
  uint8_t *topic_id, QoS qos = QoS::BEST_EFFORT);
/// Announces a subscriber topic against the session.
/**
 * A subscriber's table and type index live in its own typed record, so
 * the registry needs only the record and the dispatch that reaches it.
 * The default serves the topic best effort, as an unqualified r2s.yaml
 * entry does. The name is kept by reference and re-read at every
 * announce; the Subscription constructors enforce the lifetime.
 *
 * \param[in] owner the declaring node's address, compared by address only.
 * \param[in] topic what to listen on, kept by reference.
 * \param[in] type_name the announced type name.
 * \param[in] type_hash the first eight bytes of the type hash.
 * \param[in,out] record the typed subscriber record to keep.
 * \param[in] dispatch how to reach the record.
 * \param[out] topic_id where the announced id lands.
 * \param[in] qos how the bridge serves the topic.
 * \return R2S_OK with the id stored, R2S_ERR_NOT_REGISTERED when the
 * owner is foreign, the table is closed or full, or a name is null.
 */
r2s_status_t register_subscriber(
  const void *owner, const char *topic, const char *type_name,
  const uint8_t *type_hash, void *record,
  void (*dispatch)(void *, const uint8_t *, uint16_t, uint8_t, uint8_t),
  uint8_t *topic_id, QoS qos = QoS::BEST_EFFORT);
/// Sends one encoded message on an announced topic.
/**
 * \param[in] topic_id the announced id to send on.
 * \param[in] msg the message bytes to encode.
 * \return R2S_OK when the frame left, R2S_ERR_NOT_REGISTERED for an
 * unknown id, R2S_ERR_TOPIC_REJECTED when the host refused the topic,
 * R2S_ERR_NOT_CONNECTED while the session announces, R2S_ERR_TX_BUSY
 * with no free frame, or the encode error.
 */
r2s_status_t publish(uint8_t topic_id, const void *msg);
/// Clears one publisher record.
/**
 * Runs from the publisher's destructor, so a destroyed publisher never
 * leaves a stale record behind. Always clears the record; sets the
 * registration error when the table already closed with the first spin.
 *
 * \param[in] topic_id the announced id to clear.
 */
void unregister_publisher(uint8_t topic_id);
/// Clears one subscriber record.
/**
 * Runs from the subscription's destructor, so a destroyed subscription
 * never leaves a stale dispatch behind. Always clears the record, and
 * later frames for the topic are refused; sets the registration error
 * when the table already closed with the first spin.
 *
 * \param[in] topic_id the announced id to clear.
 */
void unregister_subscriber(uint8_t topic_id);
/// Serves the link once.
/**
 * Returns at once while a user callback runs: the frame being dispatched
 * releases only after its handler returns, so a nested poll would
 * redeliver it.
 */
void spin(void);
/// True when the firmware asked for something the runtime refused.
/**
 * \return Whether a registration failed.
 */
bool registration_error(void);
} // namespace detail

/* The runtime classes live in their own inline namespace: the Arduino
 * library compiles this translation unit beside every static sketch, so
 * the two Nodes keep distinct mangled names and link side by side. */
inline namespace runtime_api
{
/// The firmware's node.
/**
 * It names the session and owns the topics declared against it. One
 * node per firmware, since the core has one session.
 */
class Node
{
public:
  /// Names the node the session announces.
  /**
   * A literal or a static array binds directly; any other pointer needs
   * an r2s::static_name, so a name built in a shorter-lived buffer is
   * refused instead of dangling across reconnects. A second node sets
   * the registration error, because the core has one session to
   * announce.
   *
   * \param[in] N the size of the name array, including its terminator.
   * \param[in] name the announced node name, kept by reference.
   */
  template<size_t N>
  explicit Node(const char (& name)[N])
  : m_name(name), m_owned(false)
  {
    claim();
  }
  /// Names the node the session announces from a static pointer.
  /**
   * The escape hatch for a name the caller keeps alive another way,
   * such as a static pointer: the wrapper records that promise at the
   * call site. A second node sets the registration error, because the
   * core has one session to announce.
   *
   * \param[in] name the announced node name, kept by reference.
   */
  explicit Node(static_name name)
  : m_name(name.value), m_owned(false)
  {
    claim();
  }
  /// Any other name form names nothing: wrap it before announcing.
  /**
   * This overload refuses the call, so only a literal, a static array
   * or an r2s::static_name reaches the constructors above. It is a
   * template because a plain pointer overload would also catch literals.
   *
   * \tparam T the rejected node name type.
   * \param[in] name the rejected node name.
   */
  template<typename T>
  Node(T name) = delete;

  /// Runs the session.
  /**
   * The first call binds the topic table and starts the handshake, the
   * later ones serve the link. A call from inside a callback returns at
   * once: the frame being dispatched releases only after its handler
   * returns, so a nested poll would redeliver it.
   */
  void spin_some();

  /// True while the handshake completed and user traffic may flow.
  /**
   * \return Whether the session is connected.
   */
  bool connected() const;

  /// Milliseconds since boot, taken from the port tick.
  /**
   * The time channel leaves it alone: stamp() carries the shared clock
   * once a correction anchors it, and reads {0, 0} before that.
   *
   * \return Ticks since boot in milliseconds.
   */
  uint32_t now() const;

#ifdef R2S_WITH_TIME
  /// The MCU's ROS time, the shape of builtin_interfaces/Time.
  /**
   * Copies r2s_now() field by field. It reads {0, 0} while no correction
   * anchors the clock, so a sketch that stamps messages checks
   * time_synced() first.
   *
   * \return The current ROS time, or {0, 0} while unsynced.
   */
  builtin_interfaces::msg::Time stamp() const;

  /// True while a correction anchors the clock.
  /**
   * \return Nonzero when time is synced, 0 otherwise.
   */
  bool time_synced() const;
#else
  /// The MCU's ROS time; needs the time channel.
  /**
   * Calling it without R2S_WITH_TIME fails to compile with the message
   * below, so a topics-only build never pays for the time channel.
   *
   * \tparam T unused; keeps the failure on the calling line.
   * \return Nothing; the call does not compile.
   */
  template<typename T = void>
  builtin_interfaces::msg::Time stamp() const
  {
    static_assert(!sizeof(T *), "r2s::Node::stamp() needs R2S_WITH_TIME");
    builtin_interfaces::msg::Time out;

    out.sec = 0;
    out.nanosec = 0u;
    return out;
  }

  /// True while a correction anchors the clock; needs the time channel.
  /**
   * Calling it without R2S_WITH_TIME fails to compile with the message
   * below, so a topics-only build never pays for the time channel.
   *
   * \tparam T unused; keeps the failure on the calling line.
   * \return Nothing; the call does not compile.
   */
  template<typename T = void>
  bool time_synced() const
  {
    static_assert(!sizeof(T *), "r2s::Node::time_synced() needs R2S_WITH_TIME");
    return false;
  }
#endif

  /// True when the firmware asked for something the runtime refused.
  /**
   * A second node, a topic, service or action declared after the table
   * closed, or a table the session would not bind. The one flag covers
   * every channel: a service or action refusal sets it the same way a
   * topic refusal does.
   *
   * \return Whether a registration failed.
   */
  bool registration_error() const;

  /// Starts the port at baud.
  /**
   * On a board the port glue also takes the stream, so the core reads
   * it; elsewhere the port is started and nothing else, so a host build
   * needs no Arduino header.
   *
   * \tparam PortT the port type, which must offer
   * begin(unsigned long), as every Arduino stream does.
   * \param[in,out] port the stream to start and serve.
   * \param[in] baud the line speed to start it at.
   */
  template<typename PortT> void begin(PortT & port, unsigned long baud)
  {
#ifdef ARDUINO
    detail::arduino_port_begin(port, baud);
#else
    port.begin(baud);
#endif
  }

  /// The registration a sketch calls directly.
  /**
   * The templates register through the detail seam instead, which needs
   * no constructed node. A topic this refuses leaves the node with its
   * registration error set. The default serves the topic best effort,
   * so existing sketches keep announcing what they always announced.
   * The name is kept by reference and re-read at every announce; the
   * Publisher constructors enforce the lifetime.
   *
   * \param[in] topic what to announce, kept by reference.
   * \param[in] table the codec table of the message type.
   * \param[in] type_index the type index inside table.
   * \param[in] type_name the announced type name.
   * \param[in] type_hash the first eight bytes of the type hash.
   * \param[out] topic_id where the announced id lands.
   * \param[in] qos how the bridge serves the topic.
   * \return R2S_OK with the id stored, R2S_ERR_NOT_REGISTERED when the
   * owner is foreign, the table is closed or full, or a name is null.
   */
  r2s_status_t register_publisher(
    const char *topic, const r2s_codec_table_t *table, uint16_t type_index,
    const char *type_name, const uint8_t *type_hash, uint8_t *topic_id,
    QoS qos = QoS::BEST_EFFORT);
  /// The registration a sketch calls directly.
  /**
   * The Subscription template registers through the detail seam instead,
   * which needs no constructed node. A topic this refuses leaves the
   * node with its registration error set. The default serves the topic
   * best effort, so existing sketches keep announcing what they always
   * announced. The name is kept by reference and re-read at every
   * announce; the Subscription constructors enforce the lifetime.
   *
   * \param[in] topic what to listen on, kept by reference.
   * \param[in] type_name the announced type name.
   * \param[in] type_hash the first eight bytes of the type hash.
   * \param[in,out] record the typed subscriber record to keep.
   * \param[in] dispatch how to reach the record.
   * \param[out] topic_id where the announced id lands.
   * \param[in] qos how the bridge serves the topic.
   * \return R2S_OK with the id stored, R2S_ERR_NOT_REGISTERED when the
   * owner is foreign, the table is closed or full, or a name is null.
   */
  r2s_status_t register_subscriber(
    const char *topic, const char *type_name, const uint8_t *type_hash,
    void *record,
    void (*dispatch)(void *, const uint8_t *, uint16_t, uint8_t, uint8_t),
    uint8_t *topic_id, QoS qos = QoS::BEST_EFFORT);

  /// No copies: one node owns the session.
  Node(const Node &) = delete;
  /// No copies: one node owns the session.
  Node & operator=(const Node &) = delete;
  /// No moves: one node owns the session.
  Node(Node &&) = delete;
  /// No moves: one node owns the session.
  Node & operator=(Node &&) = delete;

private:
  /// Claims the core's one session for the name the constructor stored.
  /**
   * A second node sets the registration error instead of taking the
   * session away.
   */
  void claim(void);

  const char *m_name;
  bool m_owned;
};

template<typename T>
/// Publishes messages of one type on one topic.
/**
 * One object announces one topic, so copies and moves would share its
 * announced id: both are deleted. Destroying it clears its registry
 * record; after the first spin that also sets the registration error.
 *
 * \tparam T the message type this publisher sends.
 */
class Publisher
{
public:
  /// Announces the topic against the node.
  /**
   * A literal or a static array binds directly; any other pointer needs
   * an r2s::static_name, so a topic built in a shorter-lived buffer is
   * refused instead of dangling across reconnects. The registry is
   * zero-initialized, so a publisher constructed before its node still
   * announces: construction order across source files never matters.
   * A table that already closed refuses it, and the node keeps its
   * registration error. The parameter is not named node, since a sketch
   * names its own node that way and the warning would fire on every
   * such sketch. The default announces best effort, so a sketch without
   * the argument keeps its old announce.
   *
   * \param[in] N the size of the topic array, including its terminator.
   * \param[in,out] owner the node to announce against.
   * \param[in] topic what to announce, kept by reference.
   * \param[in] qos how the bridge serves the topic.
   */
  template<size_t N>
  Publisher(Node & owner, const char (& topic)[N], QoS qos = QoS::BEST_EFFORT)
  : Publisher(owner, static_name(topic), qos)
  {
  }
  /// Announces the topic against the node from a static pointer.
  /**
   * The escape hatch for a topic the caller keeps alive another way,
   * such as a static pointer: the wrapper records that promise at the
   * call site. A table that already closed refuses it, as does a node
   * that does not own the session, and the node keeps its registration
   * error.
   *
   * \param[in,out] owner the node to announce against.
   * \param[in] topic what to announce, kept by reference.
   * \param[in] qos how the bridge serves the topic.
   */
  Publisher(Node & owner, static_name topic, QoS qos = QoS::BEST_EFFORT)
  {
    /* A declaration the frame cannot hold fails here instead of failing
     * every publish at run time. The topic frame is the payload with its
     * four framing bytes (FRM-2). */
    static_assert(msg_traits<T>::max_payload() + 4u <= R2S_MAX_FRAME,
      "r2s::Publisher payload exceeds R2S_MAX_FRAME: raise the frame or shrink the type");
    uint8_t id = 0xFFu;

    m_topic_id = 0xFFu;
    (void)detail::register_publisher(&owner, topic.value, msg_traits<T>::table(),
          msg_traits<T>::type_index(),
      msg_traits<T>::type_name(), msg_traits<T>::type_hash(), &id, qos);
    m_topic_id = id;
  }
  /// Any other name form announces nothing: wrap it before announcing.
  /**
   * This overload refuses the call, so only a literal, a static array
   * or an r2s::static_name reaches the constructors above. It is a
   * template because a plain pointer overload would also catch literals.
   *
   * \tparam U the rejected topic type.
   * \param[in,out] owner the node to announce against.
   * \param[in] topic the rejected topic.
   * \param[in] qos how the bridge serves the topic.
   */
  template<typename U>
  Publisher(Node & owner, U topic, QoS qos = QoS::BEST_EFFORT) = delete;

  /// No copies: one publisher announces one topic.
  Publisher(const Publisher &) = delete;
  /// No copies: one publisher announces one topic.
  Publisher & operator=(const Publisher &) = delete;
  /// No moves: one publisher announces one topic.
  Publisher(Publisher &&) = delete;
  /// No moves: one publisher announces one topic.
  Publisher & operator=(Publisher &&) = delete;

  /// Clears the publisher's registry record.
  /**
   * The record always clears, so no stale entry survives; destroying
   * after the first spin also sets the registration error, since the
   * announced topic outlives its publisher.
   */
  ~Publisher()
  {
    if (m_topic_id != 0xFFu) {
      detail::unregister_publisher(m_topic_id);
    }
  }

  /// True when the registry accepted the topic.
  /**
   * A post-bind or foreign-owner registration refuses, and so does a
   * full table or a name the frame cannot carry: ok() then reads false,
   * and the node carries the registration error.
   *
   * \return True when the topic registered.
   */
  bool ok() const
  {
    return m_topic_id != 0xFFu;
  }

  /// Sends the message on the wire.
  /**
   * Fails with the not-connected error while the session announces,
   * with the not-registered error when the sketch never registered the
   * topic, with the rejected error when the host did not accept it,
   * and with the bounds error when the message does not fit; each
   * failure sends nothing.
   *
   * \param[in] msg the message to send.
   * \return R2S_OK when the frame left, or the refusal that sent
   * nothing.
   */
  R2S_NODISCARD r2s_status_t publish(const T & msg)
  {
    if (m_topic_id == 0xFFu) {
      return R2S_ERR_NOT_REGISTERED;
    }
    return detail::publish(m_topic_id, &msg);
  }

private:
  uint8_t m_topic_id;
};

template<typename T>
/// Receives messages of one type on one topic.
/**
 * Calls the handler with the message it decoded. One object owns one
 * dispatch slot, so copies and moves would share its record: both are
 * deleted. Destroying it clears its dispatch slot, and later frames
 * for the topic are refused instead of reaching a dead record;
 * destroying it after the first spin also sets the registration
 * error, since the announced topic outlives its handler. Sketches
 * declare it at file scope, next to the node. The handler must not
 * spin the node or make a blocking call: the dispatch releases the
 * frame only after the handler returns, so a nested spin would
 * redeliver the same message and a blocking call never returns. A
 * spin_some from inside one returns at once, and a blocking service
 * call refuses.
 *
 * \tparam T the message type this subscription receives.
 */
class Subscription
{
public:
  /// Announces the topic against the node and stores the handler.
  /**
   * A literal or a static array binds directly; any other pointer needs
   * an r2s::static_name, so a topic built in a shorter-lived buffer is
   * refused instead of dangling across reconnects. The registry is
   * zero-initialized, so a subscription constructed before its node
   * still announces: construction order across source files never
   * matters. A capture-less lambda converts to the function pointer
   * the handler takes. The parameter is not named node, since a sketch
   * names its own node that way and the warning would fire on every
   * such sketch. The default announces best effort, so a sketch without
   * the argument keeps its old announce.
   *
   * \param[in] N the size of the topic array, including its terminator.
   * \param[in,out] owner the node to announce against.
   * \param[in] topic what to listen on, kept by reference.
   * \param[in] callback the handler to call with each message.
   * \param[in] qos how the bridge serves the topic.
   */
  template<size_t N>
  Subscription(
    Node & owner, const char (& topic)[N], void (*callback)(const T & msg),
    QoS qos = QoS::BEST_EFFORT)
  : Subscription(owner, static_name(topic), callback, qos)
  {
  }
  /// Announces the topic against the node and stores the handler.
  /**
   * The escape hatch for a topic the caller keeps alive another way,
   * such as a static pointer: the wrapper records that promise at the
   * call site. A capture-less lambda converts to the function pointer
   * the handler takes.
   *
   * \param[in,out] owner the node to announce against.
   * \param[in] topic what to listen on, kept by reference.
   * \param[in] callback the handler to call with each message.
   * \param[in] qos how the bridge serves the topic.
   */
  Subscription(
    Node & owner, static_name topic, void (*callback)(const T & msg),
    QoS qos = QoS::BEST_EFFORT)
  {
    /* A declaration the frame cannot hold fails here instead of dropping
     * every frame at run time. The topic frame is the payload with its
     * four framing bytes (FRM-2). */
    static_assert(msg_traits<T>::max_payload() + 4u <= R2S_MAX_FRAME,
      "r2s::Subscription payload exceeds R2S_MAX_FRAME: raise the frame or shrink the type");
    uint8_t id = 0xFFu;

    m_topic_id = 0xFFu;
    m_subscriber.table = msg_traits<T>::table();
    m_subscriber.type_index = msg_traits<T>::type_index();
    m_subscriber.storage = &m_storage;
    m_subscriber.callback = callback;
    (void)detail::register_subscriber(&owner, topic.value, msg_traits<T>::type_name(),
      msg_traits<T>::type_hash(), &m_subscriber, &detail::dispatch_subscriber<T>, &id, qos);
    m_topic_id = id;
  }
  /// Any other name form listens on nothing: wrap it before announcing.
  /**
   * This overload refuses the call, so only a literal, a static array
   * or an r2s::static_name reaches the constructors above. It is a
   * template because a plain pointer overload would also catch literals.
   *
   * \tparam U the rejected topic type.
   * \param[in,out] owner the node to announce against.
   * \param[in] topic the rejected topic.
   * \param[in] callback the handler to call with each message.
   * \param[in] qos how the bridge serves the topic.
   */
  template<typename U>
  Subscription(
    Node & owner, U topic, void (*callback)(const T & msg),
    QoS qos = QoS::BEST_EFFORT) = delete;

  /// No copies: one subscription owns one dispatch slot.
  Subscription(const Subscription &) = delete;
  /// No copies: one subscription owns one dispatch slot.
  Subscription & operator=(const Subscription &) = delete;
  /// No moves: one subscription owns one dispatch slot.
  Subscription(Subscription &&) = delete;
  /// No moves: one subscription owns one dispatch slot.
  Subscription & operator=(Subscription &&) = delete;

  /// Clears the subscription's dispatch slot.
  /**
   * The slot always clears, so no frame reaches the dead record;
   * destroying after the first spin also sets the registration error,
   * since the announced topic outlives its handler.
   */
  ~Subscription()
  {
    if (m_topic_id != 0xFFu) {
      detail::unregister_subscriber(m_topic_id);
    }
  }

  /// True when the registry accepted the topic.
  /**
   * A post-bind or foreign-owner registration refuses, and so does a
   * full table or a name the frame cannot carry: ok() then reads false,
   * and the node carries the registration error.
   *
   * \return True when the topic registered.
   */
  bool ok() const
  {
    return m_topic_id != 0xFFu;
  }

private:
  // Each subscription holds its own copy of the message, as the
  // rosserial API does, so two subscriptions never share a buffer.
  T m_storage;
  detail::subscriber<T> m_subscriber;
  uint8_t m_topic_id;
};
} // namespace runtime_api
} // namespace r2s

#ifdef R2S_TESTING
/* Host test builds only: empties the registry, so one binary runs many
 * tests from the same power-up state. */
extern "C" void r2s_runtime_test_reset(void);
#endif

#endif

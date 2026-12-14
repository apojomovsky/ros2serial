// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* runtime: the registry behind the ROS 2-named runtime API. It holds the
 * RAM topic table the core announces, the records the publish and dispatch
 * paths use, and the one dispatch hook the core calls. The core itself
 * keeps no function pointer; the callbacks live here. */
#include "r2s/runtime.hpp"

#ifdef R2S_WITH_TIME
#include <builtin_interfaces/msg/time.hpp>
#endif

#ifdef R2S_WITH_SERVICES
#include "r2s/service.hpp"
#endif

#ifdef R2S_WITH_ACTIONS
#include "r2s/action.hpp"
#endif

#include "r2s/r2s_error.h"
#include "r2s/r2s_tx.h"

/* The RAM the runtime costs, named so a size report can find it: the topic
 * table the core announces, and the records beside it. */
extern "C" {
r2s_topic_t r2s_runtime_topics[R2S_TOPIC_MAX_COUNT];
}

/* One publisher's codec parameters, kept beside the entry it announces. */
struct publisher_record
{
  const r2s_codec_table_t *table;
  uint16_t type_index;
  uint8_t topic_id;
};

/* One subscriber's storage and the typed dispatch that reaches it. */
struct subscriber_record
{
  void *record;
  void (*dispatch)(void *, const uint8_t *, uint16_t, uint8_t, uint8_t);
  uint8_t topic_id;
};

extern "C" {
publisher_record r2s_runtime_publishers[R2S_TOPIC_MAX_COUNT];
subscriber_record r2s_runtime_subscribers[R2S_TOPIC_MAX_COUNT];
}

namespace
{
/* The whole runtime state beside the tables: the counts, the flag the
 * firmware asks about, and the node that owns the session. The bound and
 * the claim live in the shared helper, so every channel admits through
 * the same rules. */
struct registry
{
  uint8_t topic_count;
  uint8_t publisher_count;
  uint8_t subscriber_count;
  uint8_t error;
  const char *node_name;
};

registry reg;

/* The first user topic id; the ids below 16 are the system channels
 * (FRM-3). */
#define R2S_RUNTIME_FIRST_TOPIC_ID 16u

uint8_t find_publisher(uint8_t topic_id)
{
  uint8_t i;

  for (i = 0u; i < reg.publisher_count; i++) {
    if (r2s_runtime_publishers[i].topic_id == topic_id) {
      return i;
    }
  }
  return 0xFFu;
}

uint8_t find_subscriber(uint8_t topic_id)
{
  uint8_t i;

  for (i = 0u; i < reg.subscriber_count; i++) {
    if (r2s_runtime_subscribers[i].topic_id == topic_id) {
      return i;
    }
  }
  return 0xFFu;
}

/* Adds one entry to the table and hands back the id it took. The ids run
 * from 16 in construction order, and the flags carry the direction, the
 * narrow bit of the build and the caller's QoS bits (CTL-4). */
r2s_status_t add_topic(
  const char *topic, const char *type_name, const uint8_t *type_hash, uint8_t direction,
  uint8_t qos, uint8_t *topic_id)
{
  r2s_topic_t *entry;
  uint8_t i;

  /* The callers admit through the shared helper first, so a post-bind or
   * foreign-owner registration never reaches the table. */
  if (reg.topic_count >= R2S_TOPIC_MAX_COUNT) {
    reg.error = 1u;
    return R2S_ERR_NOT_REGISTERED;
  }
  if (topic == nullptr || type_name == nullptr || type_hash == nullptr) {
    reg.error = 1u;
    return R2S_ERR_NOT_REGISTERED;
  }
  entry = &r2s_runtime_topics[reg.topic_count];
  entry->topic_id = (uint8_t)(R2S_RUNTIME_FIRST_TOPIC_ID + reg.topic_count);
  entry->flags = (uint8_t)(direction | R2S_RUNTIME_NARROW_FLAG | qos);
  for (i = 0u; i < 8u; i++) {
    entry->type_hash[i] = type_hash[i];
  }
  entry->type_name = type_name;
  entry->topic_name = topic;
  *topic_id = entry->topic_id;
  reg.topic_count++;
  return R2S_OK;
}

/* Admits one declaration through the shared rules: a foreign owner or a
 * post-bind registration sets the error and refuses. */
bool admit(const void *owner)
{
  return r2s::detail::registry_admit(owner, reg.error);
}
} // namespace

namespace r2s
{
namespace detail
{
r2s_status_t register_publisher(
  const void *owner, const char *topic, const r2s_codec_table_t *table,
  uint16_t type_index, const char *type_name, const uint8_t *type_hash,
  uint8_t *topic_id, QoS qos)
{
  uint8_t id = 0xFFu;
  r2s_status_t rc;

  if (!admit(owner)) {
    return R2S_ERR_NOT_REGISTERED;
  }
  rc = add_topic(topic, type_name, type_hash, 0x00u, static_cast<uint8_t>(qos), &id);
  if (rc != R2S_OK) {
    return rc;
  }
  r2s_runtime_publishers[reg.publisher_count].table = table;
  r2s_runtime_publishers[reg.publisher_count].type_index = type_index;
  r2s_runtime_publishers[reg.publisher_count].topic_id = id;
  reg.publisher_count++;
  *topic_id = id;
  return R2S_OK;
}

r2s_status_t register_subscriber(
  const void *owner, const char *topic, const char *type_name,
  const uint8_t *type_hash, void *record,
  void (*dispatch)(void *, const uint8_t *, uint16_t, uint8_t, uint8_t),
  uint8_t *topic_id, QoS qos)
{
  uint8_t id = 0xFFu;
  r2s_status_t rc;

  if (!admit(owner)) {
    return R2S_ERR_NOT_REGISTERED;
  }
  rc = add_topic(topic, type_name, type_hash, 0x01u, static_cast<uint8_t>(qos), &id);
  if (rc != R2S_OK) {
    return rc;
  }
  r2s_runtime_subscribers[reg.subscriber_count].record = record;
  r2s_runtime_subscribers[reg.subscriber_count].dispatch = dispatch;
  r2s_runtime_subscribers[reg.subscriber_count].topic_id = id;
  reg.subscriber_count++;
  *topic_id = id;
  return R2S_OK;
}

void unregister_publisher(uint8_t topic_id)
{
  uint8_t index = find_publisher(topic_id);

  if (index == 0xFFu) {
    return;
  }
  r2s_runtime_publishers[index].table = nullptr;
  r2s_runtime_publishers[index].type_index = 0u;
  r2s_runtime_publishers[index].topic_id = 0xFFu;
  if (detail::registry_is_bound()) {
    reg.error = 1u;
  }
}

void unregister_subscriber(uint8_t topic_id)
{
  uint8_t index = find_subscriber(topic_id);

  if (index == 0xFFu) {
    return;
  }
  /* The topic id stays: the dispatch keeps finding the slot and refuses
   * the frame without a report, instead of naming an unknown topic for
   * an id the session announced. */
  r2s_runtime_subscribers[index].record = nullptr;
  r2s_runtime_subscribers[index].dispatch = nullptr;
  if (detail::registry_is_bound()) {
    reg.error = 1u;
  }
}

r2s_status_t publish(uint8_t topic_id, const void *msg)
{
  uint8_t index = find_publisher(topic_id);
  uint8_t table_index;
  uint8_t narrow;
  uint8_t seq;
  uint8_t field = 0xFFu;
  r2s_codec_out_t out = {nullptr, 0u, 0u, 0u};
  int8_t rc;

  if (index == 0xFFu) {
    return R2S_ERR_NOT_REGISTERED;
  }
  if (r2s_connected() == 0u) {
    r2s_error_note(R2S_ERROR_NOT_CONNECTED, topic_id, 0xFFu, 1u);
    return R2S_ERR_NOT_CONNECTED;
  }
  table_index = r2s_session_find_topic(topic_id);
  if (table_index == 0xFFu || r2s_session_topic_status(table_index) != 0u) {
    return R2S_ERR_TOPIC_REJECTED;
  }
  /* The announced flags are the truth for the wire, so the narrow bit
   * comes from them and not from the build (CTL-5). */
  narrow = (uint8_t)(r2s_session_topic_flags(table_index) & 0x02u);
  /* The payload is measured first, so a message that does not fit fails
   * before anything is written (DSC-35). */
  rc = r2s_codec_encode(r2s_runtime_publishers[index].table,
        r2s_runtime_publishers[index].type_index, msg,
                          narrow, &out, &field);
  if (rc != R2S_OK) {
    return rc;
  }
  seq = r2s_session_tx_seq(table_index);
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
  r2s_session_advance_tx_seq(table_index);
  out.to_tx = 1u;
  out.len = 0u;
  (void)r2s_codec_encode(r2s_runtime_publishers[index].table,
        r2s_runtime_publishers[index].type_index, msg,
                           narrow, &out, &field);
  (void)r2s_tx_end();
  return R2S_OK;
}

void spin(void)
{
  /* A spin from inside a callback returns at once: the framer still holds
   * the frame being dispatched, so a nested poll would redeliver it. */
  if (in_dispatch()) {
    return;
  }
  r2s_spin_some();
}

bool registration_error(void)
{
  return reg.error != 0u;
}
} // namespace detail

inline namespace runtime_api
{
void Node::claim(void)
{
  /* The core has one session, so one node announces it. A second node
   * sets the error flag instead of taking the session away. */
  if (detail::registry_claim(this)) {
    reg.node_name = m_name;
    m_owned = true;
  } else {
    reg.error = 1u;
  }
}

void Node::spin_some()
{
  /* A spin from inside a callback returns at once, and skips the service
   * pump with it: both would re-enter the dispatch in progress. */
  if (detail::in_dispatch()) {
    return;
  }
  if (m_owned && !detail::registry_is_bound()) {
    /* The tables close with the first spin: the session binds them and
     * starts announcing, and a declaration after that is refused in
     * every channel through the shared bound. */
    detail::registry_note_bound();
    if (reg.node_name == nullptr ||
      r2s_session_configure_ram(reg.node_name, r2s_runtime_topics, reg.topic_count) != R2S_OK)
    {
      reg.error = 1u;
      return;
    }
    r2s_init();
  }
  detail::spin();
#ifdef R2S_WITH_SERVICES
  service::detail::pump_services();
#endif
#ifdef R2S_WITH_ACTIONS
  action::detail::pump_lost_goals();
#endif
}

bool Node::connected() const
{
  return r2s_connected() != 0u;
}

uint32_t Node::now() const
{
  /* The tick is not always a millisecond: the session converts it with
   * the same factor, so the two agree on the time of day (CTL-8). The
   * tick is divided first, since a product of the tick and the scale
   * would overflow 32 bits on a small target. */
  uint32_t tick = r2s_port_tick();

  if (R2S_TICK_HZ == 1000u) {
    return tick;
  }
  return (tick / (uint32_t)R2S_TICK_HZ) * 1000u +
         (((tick % (uint32_t)R2S_TICK_HZ) * 1000u) / (uint32_t)R2S_TICK_HZ);
}

bool Node::registration_error() const
{
  /* The one flag per node: a topic, service or action refusal each sets
   * it, so the sketch checks one call whatever it declared. */
  if (detail::registration_error()) {
    return true;
  }
#ifdef R2S_WITH_SERVICES
  if (service::detail::registration_error()) {
    return true;
  }
#endif
#ifdef R2S_WITH_ACTIONS
  if (action::detail::registration_error()) {
    return true;
  }
#endif
  return false;
}

#ifdef R2S_WITH_TIME
builtin_interfaces::msg::Time Node::stamp() const
{
  /* The two shapes hold the same fields, so the copy names each one and
   * never assumes their layouts match. */
  r2s_time_t now = r2s_now();
  builtin_interfaces::msg::Time out;

  out.sec = now.sec;
  out.nanosec = now.nanosec;
  return out;
}

bool Node::time_synced() const
{
  return r2s_time_synced() != 0u;
}
#endif

r2s_status_t Node::register_publisher(
  const char *topic, const r2s_codec_table_t *table, uint16_t type_index,
  const char *type_name, const uint8_t *type_hash, uint8_t *topic_id,
  QoS qos)
{
  /* The registry is zero-initialized, so this needs no constructed node:
   * the templates register through the detail seam for the same reason. */
  return detail::register_publisher(
    this, topic, table, type_index, type_name, type_hash, topic_id, qos);
}

r2s_status_t Node::register_subscriber(
  const char *topic, const char *type_name, const uint8_t *type_hash,
  void *record,
  void (*dispatch)(void *, const uint8_t *, uint16_t, uint8_t, uint8_t),
  uint8_t *topic_id, QoS qos)
{
  /* The registry is zero-initialized, so this needs no constructed node:
   * the templates register through the detail seam for the same reason. */
  return detail::register_subscriber(
    this, topic, type_name, type_hash, record, dispatch, topic_id, qos);
}
} // namespace runtime_api
} // namespace r2s

/* The hook the core calls for a user frame. It is weak, so a sketch that
 * links the static API keeps its own generated dispatch. */
extern "C" __attribute__((weak)) void r2s_codec_dispatch(
  uint8_t topic_id, uint8_t seq,
  const uint8_t *payload, uint16_t len)
{
  uint8_t index = find_subscriber(topic_id);
  uint8_t table_index;
  uint8_t narrow;

  if (index == 0xFFu) {
    /* A frame for no registered topic names an unknown id; one for a
     * publisher is refused without a report. */
    if (find_publisher(topic_id) == 0xFFu) {
      r2s_error_note(R2S_ERROR_UNKNOWN_TOPIC, topic_id, 0xFFu, 1u);
    }
    r2s_framer_count_refused();
    return;
  }
  if (r2s_runtime_subscribers[index].dispatch == nullptr) {
    /* The subscription died before the frame arrived: its destructor
     * cleared the slot, so the frame is refused instead of reaching
     * the dead record. */
    r2s_framer_count_refused();
    return;
  }
  table_index = r2s_session_find_topic(topic_id);
  if (table_index == 0xFFu || r2s_session_topic_status(table_index) != 0u) {
    r2s_framer_count_refused();
    return;
  }
  narrow = (uint8_t)(r2s_session_topic_flags(table_index) & 0x02u);
  (void)r2s_session_note_rx_seq(table_index, seq);
  r2s_runtime_subscribers[index].dispatch(r2s_runtime_subscribers[index].record, payload, len,
    narrow,
                                            topic_id);
}

#ifdef R2S_TESTING
extern "C" void r2s_runtime_test_reset(void)
{
  uint8_t i;

  for (i = 0u; i < R2S_TOPIC_MAX_COUNT; i++) {
    r2s_runtime_topics[i].topic_id = 0u;
    r2s_runtime_topics[i].flags = 0u;
    r2s_runtime_topics[i].type_hash[0] = 0u;
    r2s_runtime_topics[i].type_name = nullptr;
    r2s_runtime_topics[i].topic_name = nullptr;
    r2s_runtime_publishers[i].table = nullptr;
    r2s_runtime_publishers[i].type_index = 0u;
    r2s_runtime_publishers[i].topic_id = 0u;
    r2s_runtime_subscribers[i].record = nullptr;
    r2s_runtime_subscribers[i].dispatch = nullptr;
    r2s_runtime_subscribers[i].topic_id = 0u;
  }
  reg.topic_count = 0u;
  reg.publisher_count = 0u;
  reg.subscriber_count = 0u;
  reg.error = 0u;
  reg.node_name = nullptr;
  r2s::detail::dispatch_test_reset();
  r2s::detail::registry_test_reset();
}
#endif

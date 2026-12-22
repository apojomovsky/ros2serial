// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Snapshot in, DiagnosticArray out: the H8 values as key/value pairs.
#include "r2s_bridge/diagnostics.hpp"

#include <algorithm>
#include <string>

#include "r2s_bridge/sanitize.hpp"

namespace r2s_bridge
{
namespace
{

void add_value(
  diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key,
  const std::string & value)
{
  diagnostic_msgs::msg::KeyValue entry;
  entry.key = key;
  entry.value = value;
  status.values.push_back(entry);
}

void add_topic(
  diagnostic_msgs::msg::DiagnosticStatus & status,
  const Router::TopicDiagnostics & topic)
{
  // The id disambiguates two announced topics sharing one name: the
  // snapshot lists refused topics too, so names alone collide. The name is
  // device-supplied, so it passes the sanitiser ([LOG-5]).
  const std::string head = "topic " + std::to_string(topic.topic_id) + " " +
    sanitize_device_text(topic.topic_name);
  add_value(status, head + " direction",
        topic.device_to_host ? "device to host" : "host to device");
  const char *verdict = "ok";
  if (topic.status == 1u) {
    verdict = "unknown type";
  } else if (topic.status == 2u) {
    verdict = "hash mismatch";
  } else if (topic.status == 3u) {
    verdict = "name conflict";
  }
  add_value(status, head + " status", verdict);
  // A route missing despite an ok verdict is a degraded bridge, never a
  // silent one: the key names the reason, and the snapshot below warns
  // until a repair poll heals it back to ok. The router records every
  // failed creation, so a missing route always carries its reason.
  if (topic.route_missing) {
    add_value(status, head + " route", "missing: " + sanitize_device_text(topic.route_error));
  } else {
    add_value(status, head + " route", "ok");
  }
  add_value(status, head + " reliability", topic.reliability);
  add_value(status, head + " durability", topic.durability);
  add_value(status, head + " seq gaps", std::to_string(topic.seq_gaps));
  add_value(status, head + " dropped", std::to_string(topic.dropped));
  add_value(status, head + " not connected drops", std::to_string(topic.not_connected_dropped));
  // GCOVR_EXCL_BR_START: a unit test cannot throw out of this call
  add_value(status, head + " publish failures", std::to_string(topic.publish_failures));
  // GCOVR_EXCL_BR_STOP
  // The id heads this key under #271's approved scheme, so two announced
  // topics sharing one name still render distinct keys.
  const std::string id_head = "topic " + std::to_string(topic.topic_id) + " " +
    sanitize_device_text(topic.topic_name);
  std::string errors;
  for (std::uint8_t code = 1u; code <= 6u; ++code) {
    if (code != 1u) {
      errors += " ";
    }
    errors += std::to_string(code) + "=" + std::to_string(topic.mcu_errors[code - 1u]);
  }
  add_value(status, id_head + " mcu errors", errors);
}

const char * verdict_name(std::uint8_t verdict)
{
  if (verdict == 1u) {
    return "unknown type";
  } else if (verdict == 2u) {
    return "hash mismatch";
  } else if (verdict == 3u) {
    return "name conflict";
  }
  return "ok";
}

void add_route(
  diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & head, bool missing,
  const std::string & reason)
{
  if (missing) {
    add_value(status, head + " route", "missing: " + sanitize_device_text(reason));
  } else {
    add_value(status, head + " route", "ok");
  }
}

void add_service(
  diagnostic_msgs::msg::DiagnosticStatus & status,
  const Router::ServiceDiagnostics & service)
{
  // The index heads the key the way the topic id does, so two announced
  // services sharing one name still render distinct keys.
  const std::string head = "service " + std::to_string(service.index) + " " +
    sanitize_device_text(service.service_name);
  add_value(status, head + " direction", service.mcu_serves ? "server" : "client");
  add_value(status, head + " status", verdict_name(service.status));
  add_route(status, head, service.route_missing, service.route_error);
}

void add_action(
  diagnostic_msgs::msg::DiagnosticStatus & status,
  const Router::ActionDiagnostics & action)
{
  const std::string head = "action " + std::to_string(action.index) + " " +
    sanitize_device_text(action.action_name);
  add_value(status, head + " status", verdict_name(action.status));
  add_route(status, head, action.route_missing, action.route_error);
}
}  // namespace

diagnostic_msgs::msg::DiagnosticArray diagnostics_message(
  const Router::Diagnostics & snapshot,
  const std::string & node_name,
  const std::string & hardware_id)
{
  diagnostic_msgs::msg::DiagnosticArray out;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = node_name + ": " + kDiagnosticsTaskName;
  status.hardware_id = hardware_id;
  // A silent link is an error; a link mid-handshake is transient. A
  // connected link missing a route is degraded: it warns instead of
  // reporting ok while a topic it announced has no endpoint.
  if (!snapshot.handshake_refused.empty()) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  } else if (snapshot.link_state == "connected") {
    const bool degraded =
      std::any_of(snapshot.topics.begin(), snapshot.topics.end(),
        [](const Router::TopicDiagnostics & topic) {return topic.route_missing;}) ||
      std::any_of(snapshot.services.begin(), snapshot.services.end(),
        [](const Router::ServiceDiagnostics & service) {return service.route_missing;}) ||
      std::any_of(snapshot.actions.begin(), snapshot.actions.end(),
        [](const Router::ActionDiagnostics & action) {return action.route_missing;});
    status.level = degraded ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
      diagnostic_msgs::msg::DiagnosticStatus::OK;
  } else if (snapshot.link_state == "disconnected") {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  }
  status.message = snapshot.link_state;
  // A missing handshake leaves no name; a device-supplied one passes the
  // sanitiser ([LOG-5]). An if keeps the call out of a ternary arm, whose
  // extra edges no test can cover.
  std::string mcu_node_name = "not available";
  if (!snapshot.mcu_node_name.empty()) {
    mcu_node_name = sanitize_device_text(snapshot.mcu_node_name);
  }
  add_value(status, "mcu node name", mcu_node_name);
  add_value(status, "session token", std::to_string(snapshot.session_token));
  add_value(status, "resets", std::to_string(snapshot.resets));
  add_value(status, "reset hold", snapshot.reset_hold ? "true" : "false");
  add_value(status, "reset hold remaining ms", std::to_string(snapshot.reset_hold_remaining_ms));
  add_value(status, "endpoint creations", std::to_string(snapshot.endpoint_creations));
  add_value(status, "mcu params", std::to_string(snapshot.mcu_params));
  add_value(status, "mcu params lifetime", std::to_string(snapshot.mcu_params_lifetime));
  add_value(status, "max mcu params", std::to_string(snapshot.max_mcu_params));
  add_value(status, "mcu params capped", snapshot.mcu_params_capped ? "true" : "false");
  // The entry time is steady-clock nanoseconds on the bridge's host; the
  // handshake wait judges it against its own monotonic start on that same
  // host (Linux CLOCK_MONOTONIC on both ends, 2026-12-06). Off the link
  // the key stays put with no value, so a stale time never reads fresh.
  if (snapshot.link_state == "connected") {
    add_value(status, "connected at", std::to_string(snapshot.connected_at_ns));
  } else {
    add_value(status, "connected at", "not available");
  }
  add_value(status, "boot wait expired", snapshot.boot_wait_expired ? "true" : "false");
  add_value(status, "control coalesced", std::to_string(snapshot.control_coalesced));
  add_value(status, "protocol version", std::to_string(snapshot.protocol_version));
  if (!snapshot.handshake_refused.empty()) {
    add_value(status, "handshake refused", sanitize_device_text(snapshot.handshake_refused));
  }
  add_value(status, "mcu rx frames", std::to_string(snapshot.mcu_counters.rx_frames));
  add_value(status, "mcu crc errors", std::to_string(snapshot.mcu_counters.crc_errors));
  add_value(status, "mcu rx overflows", std::to_string(snapshot.mcu_counters.rx_overflows));
  add_value(status, "mcu dropped frames", std::to_string(snapshot.mcu_counters.dropped_frames));
  for (std::uint8_t code = 1u; code <= 6u; ++code) {
    add_value(status, "mcu error code " + std::to_string(code),
                  std::to_string(snapshot.mcu_error_sums[code - 1u]));
  }
  for (const Router::TopicDiagnostics & topic : snapshot.topics) {
    add_topic(status, topic);
  }
  for (const Router::ServiceDiagnostics & service : snapshot.services) {
    add_service(status, service);
  }
  for (const Router::ActionDiagnostics & action : snapshot.actions) {
    add_action(status, action);
  }
  // Until the first CORRECTION the keys stay put with no value, so a
  // consumer can rely on their names.
  add_value(status, "time sync offset",
              snapshot.time_sync_available ? std::to_string(snapshot.time_offset_ns) :
      "not available");
  add_value(status, "time sync drift",
              snapshot.time_sync_available ? std::to_string(snapshot.time_drift_ppm) :
      "not available");
  add_value(status, "time sync round trip",
              snapshot.time_sync_available ? std::to_string(snapshot.time_round_trip_ns) :
      "not available");
  out.status.push_back(status);
  return out;
}
}  // namespace r2s_bridge

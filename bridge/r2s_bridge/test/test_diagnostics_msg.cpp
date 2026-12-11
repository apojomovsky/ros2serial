// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The /diagnostics payload rendering: a fabricated snapshot in, a
// DiagnosticArray out, through the real builder and no node.
#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include "r2s_bridge/diagnostics.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

std::map<std::string, std::string> values_of(const diagnostic_msgs::msg::DiagnosticStatus & status)
{
  std::map<std::string, std::string> out;
  for (const diagnostic_msgs::msg::KeyValue & value : status.values) {
    out[value.key] = value.value;
  }
  return out;
}

Router::Diagnostics connected_snapshot()
{
  Router::Diagnostics snapshot;
  snapshot.time_sync_available = true;
  snapshot.time_offset_ns = -1500;
  snapshot.time_drift_ppm = 12;
  snapshot.time_round_trip_ns = 2300000;
  snapshot.link_state = "connected";
  snapshot.mcu_node_name = "mcu_alpha";
  snapshot.session_token = 1u;
  snapshot.resets = 2u;
  snapshot.control_coalesced = 6u;
  snapshot.protocol_version = 2u;
  snapshot.reset_hold = true;
  snapshot.reset_hold_remaining_ms = 1500;
  snapshot.endpoint_creations = 7u;
  snapshot.mcu_counters.rx_frames = 10u;
  snapshot.mcu_counters.crc_errors = 2u;
  snapshot.mcu_counters.rx_overflows = 1u;
  snapshot.mcu_counters.dropped_frames = 3u;
  snapshot.mcu_error_sums = {{0u, 0u, 7u, 0u, 0u, 9u}};
  snapshot.connected_at_ns = 1729000000000LL;
  snapshot.boot_wait_expired = true;
  Router::TopicDiagnostics battery;
  battery.topic_id = 16u;
  battery.topic_name = "battery";
  battery.device_to_host = true;
  battery.reliability = "reliable";
  battery.durability = "transient_local";
  battery.seq_gaps = 4u;
  battery.dropped = 0u;
  battery.not_connected_dropped = 2u;
  battery.publish_failures = 1u;
  battery.mcu_errors = {{0u, 2u, 0u, 0u, 0u, 5u}};
  snapshot.topics.push_back(battery);
  Router::TopicDiagnostics cmd_vel;
  cmd_vel.topic_id = 17u;
  cmd_vel.topic_name = "cmd_vel";
  cmd_vel.device_to_host = false;
  cmd_vel.seq_gaps = 0u;
  cmd_vel.dropped = 5u;
  snapshot.topics.push_back(cmd_vel);
  return snapshot;
}

TEST(DiagnosticsMessage, ReportsConnectedSnapshot)
{
    const diagnostic_msgs::msg::DiagnosticArray message =
    diagnostics_message(connected_snapshot(), "test_node", "/dev/ttyACM0");
    ASSERT_EQ(message.status.size(), 1u);
    const diagnostic_msgs::msg::DiagnosticStatus & status = message.status[0];
    EXPECT_EQ(status.name, "test_node: link");
    EXPECT_EQ(status.hardware_id, "/dev/ttyACM0");
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
    EXPECT_EQ(status.message, "connected");
    const std::map<std::string, std::string> values = values_of(status);
    EXPECT_EQ(values.at("mcu node name"), "mcu_alpha");
    EXPECT_EQ(values.at("session token"), "1");
    EXPECT_EQ(values.at("resets"), "2");
    EXPECT_EQ(values.at("protocol version"), "2");
    EXPECT_EQ(values.at("mcu rx frames"), "10");
    EXPECT_EQ(values.at("mcu crc errors"), "2");
    EXPECT_EQ(values.at("mcu rx overflows"), "1");
    EXPECT_EQ(values.at("mcu dropped frames"), "3");
    EXPECT_EQ(values.at("mcu error code 1"), "0");
    EXPECT_EQ(values.at("mcu error code 2"), "0");
    EXPECT_EQ(values.at("mcu error code 3"), "7");
    EXPECT_EQ(values.at("mcu error code 4"), "0");
    EXPECT_EQ(values.at("mcu error code 5"), "0");
    EXPECT_EQ(values.at("mcu error code 6"), "9");
    EXPECT_EQ(values.at("topic 16 battery mcu errors"), "1=0 2=2 3=0 4=0 5=0 6=5");
    EXPECT_EQ(values.at("topic 17 cmd_vel mcu errors"), "1=0 2=0 3=0 4=0 5=0 6=0");
    EXPECT_EQ(values.at("topic 16 battery reliability"), "reliable");
    EXPECT_EQ(values.at("topic 16 battery durability"), "transient_local");
    EXPECT_EQ(values.at("topic 16 battery direction"), "device to host");
    EXPECT_EQ(values.at("topic 16 battery route"), "ok");
    EXPECT_EQ(values.at("topic 17 cmd_vel route"), "ok");
    EXPECT_EQ(values.at("topic 16 battery seq gaps"), "4");
    EXPECT_EQ(values.at("topic 16 battery dropped"), "0");
    EXPECT_EQ(values.at("topic 16 battery not connected drops"), "2");
    EXPECT_EQ(values.at("topic 16 battery publish failures"), "1");
    EXPECT_EQ(values.at("topic 17 cmd_vel direction"), "host to device");
    EXPECT_EQ(values.at("topic 17 cmd_vel seq gaps"), "0");
    EXPECT_EQ(values.at("topic 17 cmd_vel dropped"), "5");
    EXPECT_EQ(values.at("reset hold"), "true");
    EXPECT_EQ(values.at("reset hold remaining ms"), "1500");
    EXPECT_EQ(values.at("endpoint creations"), "7");
    EXPECT_EQ(values.at("mcu error code 1"), "0");
    EXPECT_EQ(values.at("mcu error code 2"), "0");
    EXPECT_EQ(values.at("mcu error code 3"), "7");
    EXPECT_EQ(values.at("mcu error code 4"), "0");
    EXPECT_EQ(values.at("mcu error code 5"), "0");
    EXPECT_EQ(values.at("mcu error code 6"), "9");
    EXPECT_EQ(values.at("topic 16 battery mcu errors"), "1=0 2=2 3=0 4=0 5=0 6=5");
    EXPECT_EQ(values.at("topic 17 cmd_vel mcu errors"), "1=0 2=0 3=0 4=0 5=0 6=0");
    EXPECT_EQ(values.at("control coalesced"), "6");
    EXPECT_EQ(values.at("connected at"), "1729000000000");
    EXPECT_EQ(values.at("boot wait expired"), "true");
    EXPECT_EQ(values.at("time sync offset"), "-1500");
    EXPECT_EQ(values.at("time sync drift"), "12");
    EXPECT_EQ(values.at("time sync round trip"), "2300000");
}
TEST(DiagnosticsMessage, ReportsMcuParameterTotals)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    snapshot.mcu_params = 3u;
    snapshot.mcu_params_lifetime = 255u;
    snapshot.max_mcu_params = 255u;
    snapshot.mcu_params_capped = true;
    const std::map<std::string, std::string> values =
    values_of(diagnostics_message(snapshot, "test_node", "").status[0]);
    EXPECT_EQ(values.at("mcu params"), "3");
    EXPECT_EQ(values.at("mcu params lifetime"), "255");
    EXPECT_EQ(values.at("max mcu params"), "255");
    EXPECT_EQ(values.at("mcu params capped"), "true");
}

TEST(DiagnosticsMessage, MissingRouteWarnsWithReason)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    Router::TopicDiagnostics battery;
    battery.topic_id = 16u;
    battery.topic_name = "battery";
    battery.device_to_host = true;
    snapshot.topics.push_back(battery);
    Router::TopicDiagnostics echo;
    echo.topic_id = 18u;
    echo.topic_name = "echo_vel";
    echo.device_to_host = true;
    echo.route_missing = true;
    echo.route_error = "no publisher or subscription: invalid topic name";
    snapshot.topics.push_back(echo);
    const diagnostic_msgs::msg::DiagnosticStatus status =
    diagnostics_message(snapshot, "test_node", "").status[0];
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    const std::map<std::string, std::string> values = values_of(status);
    EXPECT_EQ(values.at("topic 16 battery route"), "ok");
    EXPECT_EQ(values.at("topic 18 echo_vel route"),
              "missing: no publisher or subscription: invalid topic name");
}

TEST(DiagnosticsMessage, ReportsPerTopicStatus)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    const char *names[] = {"ok_topic", "unknown_topic", "mismatch_topic", "dup"};
    const std::uint8_t verdicts[] = {0u, 1u, 2u, 3u};
    for (int i = 0; i < 4; ++i) {
    Router::TopicDiagnostics topic;
    topic.topic_id = static_cast<std::uint8_t>(16u + i);
    topic.topic_name = names[i];
    topic.device_to_host = true;
    topic.status = verdicts[i];
    snapshot.topics.push_back(topic);
    }
    const std::map<std::string, std::string> values =
    values_of(diagnostics_message(snapshot, "test_node", "").status[0]);
    EXPECT_EQ(values.at("topic 16 ok_topic status"), "ok");
    EXPECT_EQ(values.at("topic 17 unknown_topic status"), "unknown type");
    EXPECT_EQ(values.at("topic 18 mismatch_topic status"), "hash mismatch");
    EXPECT_EQ(values.at("topic 19 dup status"), "name conflict");
}

// covers: SES-43
TEST(DiagnosticsMessage, ReportsAnnouncedServicesAndActions)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    Router::ServiceDiagnostics reset;
    reset.index = 0u;
    reset.service_name = "reset";
    reset.mcu_serves = true;
    snapshot.services.push_back(reset);
    Router::ServiceDiagnostics trigger;
    trigger.index = 1u;
    trigger.service_name = "trigger";
    trigger.mcu_serves = false;
    trigger.status = 1u;
    trigger.route_missing = true;
    trigger.route_error = "no endpoint: bad name";
    snapshot.services.push_back(trigger);
    Router::ActionDiagnostics spin;
    spin.index = 0u;
    spin.action_name = "spin";
    spin.status = 3u;
    snapshot.actions.push_back(spin);
    Router::ActionDiagnostics place;
    place.index = 1u;
    place.action_name = "place";
    place.status = 2u;
    snapshot.actions.push_back(place);
    const diagnostic_msgs::msg::DiagnosticStatus status =
    diagnostics_message(snapshot, "test_node", "").status[0];
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN)
        << "a missing service route degrades the link";
    const std::map<std::string, std::string> values = values_of(status);
    EXPECT_EQ(values.at("service 0 reset direction"), "server");
    EXPECT_EQ(values.at("service 0 reset status"), "ok");
    EXPECT_EQ(values.at("service 0 reset route"), "ok");
    EXPECT_EQ(values.at("service 1 trigger direction"), "client");
    EXPECT_EQ(values.at("service 1 trigger status"), "unknown type");
    EXPECT_EQ(values.at("service 1 trigger route"), "missing: no endpoint: bad name");
    EXPECT_EQ(values.at("action 0 spin status"), "name conflict");
    EXPECT_EQ(values.at("action 0 spin route"), "ok");
    EXPECT_EQ(values.at("action 1 place status"), "hash mismatch");
    EXPECT_EQ(values.at("action 1 place route"), "ok");
}

// covers: SES-43
TEST(DiagnosticsMessage, ReportsMissingActionDegradesLink)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    Router::ServiceDiagnostics reset;
    reset.index = 0u;
    reset.service_name = "reset";
    reset.mcu_serves = true;
    snapshot.services.push_back(reset);
    Router::ActionDiagnostics spin;
    spin.index = 0u;
    spin.action_name = "spin";
    spin.route_missing = true;
    spin.route_error = "no endpoint: bad name";
    snapshot.actions.push_back(spin);
    const diagnostic_msgs::msg::DiagnosticStatus status =
    diagnostics_message(snapshot, "test_node", "").status[0];
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN)
        << "a missing action route degrades the link";
    const std::map<std::string, std::string> values = values_of(status);
    EXPECT_EQ(values.at("service 0 reset route"), "ok");
    EXPECT_EQ(values.at("action 0 spin route"), "missing: no endpoint: bad name");
}

TEST(DiagnosticsMessage, SameNameTopicsKeepDistinctKeys)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    Router::TopicDiagnostics first;
    first.topic_id = 16u;
    first.topic_name = "dup";
    first.device_to_host = true;
    first.status = 0u;
    first.seq_gaps = 4u;
    snapshot.topics.push_back(first);
    Router::TopicDiagnostics second;
    second.topic_id = 17u;
    second.topic_name = "dup";
    second.device_to_host = false;
    second.status = 3u;
    second.dropped = 5u;
    snapshot.topics.push_back(second);
    const diagnostic_msgs::msg::DiagnosticArray message = diagnostics_message(snapshot, "test_node",
          "");
    ASSERT_EQ(message.status.size(), 1u);
    std::map<std::string, std::string> values;
    for (const diagnostic_msgs::msg::KeyValue & value : message.status[0].values) {
    ASSERT_TRUE(values.emplace(value.key, value.value).second) << "duplicate key " << value.key;
    }
    EXPECT_EQ(values.at("topic 16 dup direction"), "device to host");
    EXPECT_EQ(values.at("topic 16 dup status"), "ok");
    EXPECT_EQ(values.at("topic 16 dup seq gaps"), "4");
    EXPECT_EQ(values.at("topic 17 dup direction"), "host to device");
    EXPECT_EQ(values.at("topic 17 dup status"), "name conflict");
    EXPECT_EQ(values.at("topic 17 dup dropped"), "5");
}

// Two announced topics sharing one name still render distinct error keys:
// the topic id heads every per-topic error key, as #271's scheme requires.
TEST(DiagnosticsMessage, DisambiguatesSameNameErrorKeysByTopicId)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    for (const std::uint8_t id : {16u, 17u}) {
    Router::TopicDiagnostics topic;
    topic.topic_id = id;
    topic.topic_name = "dup";
    topic.device_to_host = true;
    topic.mcu_errors = {{0u, 0u, 0u, 0u, 0u, static_cast<std::uint64_t>(id)}};
    snapshot.topics.push_back(topic);
    }
    const diagnostic_msgs::msg::DiagnosticArray message = diagnostics_message(snapshot, "test_node",
          "");
    const diagnostic_msgs::msg::DiagnosticStatus & status = message.status[0];
    std::vector<std::string> keys;
    for (const diagnostic_msgs::msg::KeyValue & value : status.values) {
    keys.push_back(value.key);
    }
    EXPECT_EQ(std::count(keys.begin(), keys.end(), "topic 16 dup mcu errors"), 1);
    EXPECT_EQ(std::count(keys.begin(), keys.end(), "topic 17 dup mcu errors"), 1);
    const std::map<std::string, std::string> values = values_of(status);
    EXPECT_EQ(values.at("topic 16 dup mcu errors"), "1=0 2=0 3=0 4=0 5=0 6=16");
    EXPECT_EQ(values.at("topic 17 dup mcu errors"), "1=0 2=0 3=0 4=0 5=0 6=17");
}

TEST(DiagnosticsMessage, RendersHugeTimeSyncValues)
{
    Router::Diagnostics snapshot = connected_snapshot();
    snapshot.time_offset_ns = -9223372036854775807LL;
    snapshot.time_drift_ppm = -12345;
    snapshot.time_round_trip_ns = 9223372036854775807LL;
    const std::map<std::string, std::string> values =
    values_of(diagnostics_message(snapshot, "test_node", "").status[0]);
    EXPECT_EQ(values.at("time sync offset"), "-9223372036854775807");
    EXPECT_EQ(values.at("time sync drift"), "-12345");
    EXPECT_EQ(values.at("time sync round trip"), "9223372036854775807");
}

TEST(DiagnosticsMessage, NamesTimeSyncKeysBeforeTheFirstCorrection)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "connected";
    snapshot.time_sync_available = false;
    const std::map<std::string, std::string> values =
    values_of(diagnostics_message(snapshot, "test_node", "").status[0]);
    EXPECT_EQ(values.at("time sync offset"), "not available");
    EXPECT_EQ(values.at("time sync drift"), "not available");
    EXPECT_EQ(values.at("time sync round trip"), "not available");
    EXPECT_EQ(values.at("mcu node name"), "not available");
}

TEST(DiagnosticsMessage, HidesConnectTimeOutsideConnected)
{
    Router::Diagnostics snapshot;
    snapshot.link_state = "boot_wait";
    snapshot.connected_at_ns = 1729000000000LL;
    const std::map<std::string, std::string> values =
    values_of(diagnostics_message(snapshot, "test_node", "").status[0]);
    EXPECT_EQ(values.at("connected at"), "not available")
        << "a stale time never reads as a fresh transition";
    EXPECT_EQ(values.at("boot wait expired"), "false");
}

TEST(DiagnosticsMessage, MapsLinkStateToLevel)
{
    Router::Diagnostics down;
    down.link_state = "disconnected";
    const auto named = [](const Router::Diagnostics & snapshot) {
      return diagnostics_message(snapshot, "test_node", "").status[0];
    };
    EXPECT_EQ(named(down).level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    EXPECT_EQ(named(down).name, "test_node: link") << "a remapped bridge stays recognizable";
    Router::Diagnostics waiting;
    waiting.link_state = "boot_wait";
    EXPECT_EQ(named(waiting).level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    Router::Diagnostics shaking;
    shaking.link_state = "handshaking";
    EXPECT_EQ(named(shaking).message, "handshaking");
    EXPECT_EQ(named(shaking).level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

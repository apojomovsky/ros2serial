// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The bridge diagnostics: link state, session token, resets, protocol
// version, MCU counters, per-topic gaps and drops, and the time sync slot,
// through a real node with a scripted link and real type support.
// covers: CTL-13, FRM-15, HB-2, SES-15, SES-16, SES-19, SES-21, SES-26, SES-30, SES-33, SES-37
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include "frame_helpers.hpp"
#include "manual_clock.hpp"
#include "slot_guard.hpp"
#include "r2s_bridge/diagnostics.hpp"
#include "r2s_bridge/router.hpp"
#include "rosidl_runtime_c/type_hash.h"
extern "C" {
#include "r2s/r2s.h"
}

namespace r2s_bridge
{
namespace test
{
namespace
{

constexpr std::uint8_t kBattery = 16u;
constexpr std::uint8_t kCmdVel = 17u;
constexpr std::uint8_t kHeartbeat = 4u;
// Message ID 5 carries the MCU error reports ([ERR-1]).
constexpr std::uint8_t kErrorReport = 5u;
using Diagnostics = Router::Diagnostics;
using TopicDiagnostics = Router::TopicDiagnostics;

std::array<std::uint8_t, 8> installed_hash(const std::string & type)
{
  const auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
  const rosidl_message_type_support_t *handle =
    rclcpp::get_message_typesupport_handle(type, "rosidl_typesupport_cpp", *library);
  const rosidl_type_hash_t *hash = handle->get_type_hash_func(handle);
  std::array<std::uint8_t, 8> out{};
  std::copy(hash->value, hash->value + 8u, out.begin());
  return out;
}

std::vector<std::uint8_t> heartbeat_payload(
  std::uint16_t rx, std::uint16_t crc, std::uint16_t overflow,
  std::uint16_t dropped)
{
  const std::uint16_t fields[] = {rx, crc, overflow, dropped};
  std::vector<std::uint8_t> out;
  for (const std::uint16_t field : fields) {
    out.push_back(static_cast<std::uint8_t>(field & 0xFFu));
    out.push_back(static_cast<std::uint8_t>(field >> 8u));
  }
  return out;
}

class DiagnosticsFixture
{
public:
  DiagnosticsFixture(const std::string & name, RouterParams params, TransportFactory open = {})
  : node_(std::make_shared<rclcpp::Node>(name))
  {
    if (!open) {
      open = [this]() {return std::unique_ptr<Transport>(new HelperLink(transport_));};
    }
    router_ = std::make_unique<Router>(
            node_->get_node_topics_interface(), std::move(open), clock_, clock_, std::move(params),
      [this](SessionLog level, const std::string & text) {
        logged_levels_.push_back(level);
        logged_.push_back(text);
      });
  }

  void advance(std::uint32_t ms)
  {
    clock_.advance(std::chrono::milliseconds(ms));
    router_->poll();
  }

  // Advances past the open's transmit-silent boot window when the link
  // still waits it out, so a fresh HELLO's walk can start. A reset HELLO
  // restarts the walk at once and needs no advance.
  void advance_past_boot_wait()
  {
    if (router_->diagnostics().link_state == "boot_wait") {
      advance(2500u);
    }
  }
  // Discovery runs on background threads, so an endpoint created an instant
  // ago may not be matched yet. The wait polls the condition with a
  // deadline and returns as soon as it holds.
  template<typename Ready> void wait_until(Ready ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
    }
  }

  void script_closed()
  {
    transport_.script_read(IoStatus::kClosed);
  }

  void poll_once()
  {
    router_->poll();
  }

  // Caps the link so every write blocks, or opens it again. Pending frames
  // stay queued while blocked, which is how the test wedges the link.
  void block_writes()
  {
    transport_.limit_write(0u);
  }
  void deliver_frame(
    std::uint8_t topic_id, std::uint8_t seq,
    const std::vector<std::uint8_t> & payload)
  {
    std::vector<std::uint8_t> decoded{topic_id, seq};
    decoded.insert(decoded.end(), payload.begin(), payload.end());
    transport_.script_read(helper_wire_of(helper_with_check(decoded)));
    router_->poll();
  }

  // flags bit 0 set means the MCU subscribes (host to MCU); bit 2 selects
  // the keep-latest queue. features carries the HELLO feature bits
  // ([CTL-2]); the time bit lets the host PING.
  void handshake_full(
    std::uint32_t token, std::uint8_t cmd_vel_flags,
    std::uint8_t features = 0x00u, const std::string & node_name = "node")
  {
    deliver_frame(kHelperControl, 0u, helper_hello(token, 2u, 512u, features, node_name));
    advance_past_boot_wait();
    router_->poll();
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    deliver_frame(
            kHelperControl, 1u,
            helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
            "battery"));
    router_->poll();
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    deliver_frame(kHelperControl, 2u,
                      helper_topic(1u, kCmdVel, cmd_vel_flags, twist_hash.data(),
            "geometry_msgs/msg/Twist",
                                   "cmd_vel"));
    router_->poll();
    ASSERT_EQ(router_->publisher_count(), 1u);
    ASSERT_EQ(router_->subscription_count(), 1u);
  }

  void handshake(std::uint32_t token = 7u)
  {
    handshake_full(token, 0x01u);
  }

  void handshake_named(const std::string & node_name)
  {
    handshake_full(7u, 0x01u, 0x00u, node_name);
  }

  const std::vector<std::string> & logged() const
  {
    return logged_;
  }

  Diagnostics snapshot() const
  {
    return router_->diagnostics();
  }

  std::vector<SessionLog> log_levels_for(const std::string & needle) const
  {
    std::vector<SessionLog> out;
    for (std::size_t i = 0; i < logged_.size(); ++i) {
      if (logged_[i].find(needle) != std::string::npos) {
        out.push_back(logged_levels_[i]);
      }
    }
    return out;
  }

  Router & router()
  {
    return *router_;
  }
  rclcpp::Node::SharedPtr node()
  {
    return node_;
  }

private:
  // First, so it is destroyed last: the router below holds the only slot.
  SlotLeakGuard leak_guard_;
  FakeTransport transport_;
  ManualClock clock_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<Router> router_;
  std::vector<SessionLog> logged_levels_;
  std::vector<std::string> logged_;
};

class DiagnosticsNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  // The table is process-global: the guard fails the test that leaks a
  // slot instead of a later one.
  SlotLeakGuard leak_guard_;
};

const TopicDiagnostics * find_topic(const Diagnostics & diagnostics, std::uint8_t topic_id)
{
  for (const TopicDiagnostics & topic : diagnostics.topics) {
    if (topic.topic_id == topic_id) {
      return &topic;
    }
  }
  return nullptr;
}

TEST_F(DiagnosticsNode, ReportsBootWaitBeforeAnyHello)
{
    DiagnosticsFixture fixture("boot", RouterParams{});
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "boot_wait");
    EXPECT_EQ(diagnostics.session_token, 0u);
    EXPECT_EQ(diagnostics.resets, 0u);
    EXPECT_TRUE(diagnostics.topics.empty());
    EXPECT_EQ(diagnostics.mcu_counters.rx_frames, 0u);
    EXPECT_FALSE(diagnostics.time_sync_available);
}

TEST_F(DiagnosticsNode, ReportsDisconnectedWhenThePortNeverOpens)
{
    DiagnosticsFixture fixture("down", RouterParams{},
    []() -> std::unique_ptr<Transport> {return nullptr;});
    EXPECT_EQ(fixture.snapshot().link_state, "disconnected");
}

TEST_F(DiagnosticsNode, ReportsConnectedWithSessionTokenAfterHandshake)
{
    DiagnosticsFixture fixture("up", RouterParams{});
    fixture.handshake();
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_EQ(diagnostics.session_token, 1u) << "the first READY assigns token 1";
    EXPECT_EQ(diagnostics.resets, 0u);
    EXPECT_EQ(diagnostics.protocol_version, R2S_PROTOCOL_VERSION);
    ASSERT_EQ(diagnostics.topics.size(), 2u);
    const TopicDiagnostics *battery = find_topic(diagnostics, kBattery);
    ASSERT_NE(battery, nullptr);
    EXPECT_EQ(battery->topic_name, "battery");
    EXPECT_TRUE(battery->device_to_host);
    const TopicDiagnostics *cmd_vel = find_topic(diagnostics, kCmdVel);
    ASSERT_NE(cmd_vel, nullptr);
    EXPECT_EQ(cmd_vel->topic_name, "cmd_vel");
    EXPECT_FALSE(cmd_vel->device_to_host);
}

TEST_F(DiagnosticsNode, ReportsConnectTimeAndNoExpiryForAnUnsolicitedHello)
{
    DiagnosticsFixture fixture("time", RouterParams{});
    fixture.advance(100u);
    fixture.handshake();
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_EQ(diagnostics.connected_at_ns, 2600000000LL)
        << "the transition time is the manual clock at the handshake's end";
    EXPECT_FALSE(diagnostics.boot_wait_expired)
        << "the HELLO arrived before the boot wait ran out";
}

TEST_F(DiagnosticsNode, ReportsExpiryWhenTheBootWaitRunsOutFirst)
{
    DiagnosticsFixture fixture("expired", RouterParams{});
    fixture.advance(2500u);
    fixture.handshake();
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_TRUE(diagnostics.boot_wait_expired)
        << "the boot wait elapsed before the HELLO arrived";
    EXPECT_EQ(diagnostics.connected_at_ns, 2500000000LL)
        << "the transition time is the manual clock at the handshake's end";
}

TEST_F(DiagnosticsNode, ReportsMcuNodeNameInConnectLogAndDiagnostics)
{
    DiagnosticsFixture fixture("mcu_name", RouterParams{});
    fixture.handshake_named("mcu_alpha");
    const bool connect_line_names_mcu = std::any_of(
        fixture.logged().begin(), fixture.logged().end(),
    [](const std::string & line) {
      return line.find("connected") != std::string::npos &&
             line.find("mcu_alpha") != std::string::npos;
        });
    EXPECT_TRUE(connect_line_names_mcu) << "the connect log line names the MCU node";
    const diagnostic_msgs::msg::DiagnosticArray message =
    diagnostics_message(fixture.snapshot(), "test_node", "");
    ASSERT_EQ(message.status.size(), 1u);
    std::map<std::string, std::string> values;
    for (const diagnostic_msgs::msg::KeyValue & value : message.status[0].values) {
    values[value.key] = value.value;
    }
    ASSERT_TRUE(values.count("mcu node name") != 0u) << "the diagnostics name the MCU node";
    EXPECT_EQ(values.at("mcu node name"), "mcu_alpha");
}

TEST_F(DiagnosticsNode, SanitisesAControlByteInTheMcuNodeName)
{
    DiagnosticsFixture fixture("mcu_name", RouterParams{});
    fixture.handshake_named("mcu\x07" "box");
    const diagnostic_msgs::msg::DiagnosticArray message =
    diagnostics_message(fixture.snapshot(), "test_node", "");
    ASSERT_EQ(message.status.size(), 1u);
    std::map<std::string, std::string> values;
    for (const diagnostic_msgs::msg::KeyValue & value : message.status[0].values) {
    values[value.key] = value.value;
    }
    ASSERT_TRUE(values.count("mcu node name") != 0u) << "the diagnostics name the MCU node";
    EXPECT_EQ(values.at("mcu node name"), "mcu\\x07box");
}

TEST_F(DiagnosticsNode, NamesNoMcuNodeBeforeTheHandshake)
{
    DiagnosticsFixture fixture("down", RouterParams{},
    []() -> std::unique_ptr<Transport> {return nullptr;});
    const diagnostic_msgs::msg::DiagnosticArray message =
    diagnostics_message(fixture.snapshot(), "test_node", "");
    ASSERT_EQ(message.status.size(), 1u);
    std::map<std::string, std::string> values;
    for (const diagnostic_msgs::msg::KeyValue & value : message.status[0].values) {
    values[value.key] = value.value;
    }
    ASSERT_TRUE(values.count("mcu node name") != 0u) << "the diagnostics name the MCU node";
    EXPECT_EQ(values.at("mcu node name"), "not available");
}

TEST_F(DiagnosticsNode, ReportsANameAnnouncedInBothDirectionsAsAConflict)
{
    DiagnosticsFixture fixture("clash", RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0u, 2u));
    fixture.advance(2500u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "dup"));
    fixture.poll_once();
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "dup"));
    fixture.poll_once();
    const Diagnostics diagnostics = fixture.snapshot();
    ASSERT_EQ(diagnostics.topics.size(), 2u);
    const TopicDiagnostics *pub = find_topic(diagnostics, kBattery);
    const TopicDiagnostics *sub = find_topic(diagnostics, kCmdVel);
    ASSERT_NE(pub, nullptr);
    ASSERT_NE(sub, nullptr);
    EXPECT_EQ(pub->status, 0u);
    EXPECT_EQ(sub->status, 3u) << "the second announcement of one name is a conflict";
}

TEST_F(DiagnosticsNode, ReportsMcuCountersFromHeartbeat)
{
    DiagnosticsFixture fixture("hb", RouterParams{});
    fixture.handshake();
    fixture.deliver_frame(kHeartbeat, 0u, heartbeat_payload(10u, 2u, 1u, 3u));
    fixture.deliver_frame(kHeartbeat, 5u, heartbeat_payload(11u, 2u, 1u, 4u));
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.mcu_counters.rx_frames, 11u);
    EXPECT_EQ(diagnostics.mcu_counters.crc_errors, 2u);
    EXPECT_EQ(diagnostics.mcu_counters.rx_overflows, 1u);
    EXPECT_EQ(diagnostics.mcu_counters.dropped_frames, 4u);
}
// Error report counts ([ERR-6]) accumulate per code globally and per topic
// id where the report names one, and ride the snapshot to /diagnostics.
// covers: ERR-6
TEST_F(DiagnosticsNode, ReportsMcuErrorCountsFromReports)
{
    DiagnosticsFixture fixture("errs", RouterParams{});
    fixture.handshake();
    fixture.deliver_frame(kErrorReport, 0u, {6u, kBattery, 3u, 0u, 0xFFu});
    fixture.deliver_frame(kErrorReport, 0u, {6u, 0xFFu, 2u, 0u, 0xFFu});
    fixture.deliver_frame(kErrorReport, 0u, {2u, kCmdVel, 4u, 0u, 0xFFu});
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.mcu_error_sums[5], 5u) << "the untargeted delta adds to the code sum";
    EXPECT_EQ(diagnostics.mcu_error_sums[1], 4u);
    EXPECT_EQ(diagnostics.mcu_error_sums[0], 0u);
    const TopicDiagnostics *battery = find_topic(diagnostics, kBattery);
    ASSERT_NE(battery, nullptr);
    EXPECT_EQ(battery->mcu_errors[5], 3u);
    EXPECT_EQ(battery->mcu_errors[1], 0u);
    const TopicDiagnostics *cmd_vel = find_topic(diagnostics, kCmdVel);
    ASSERT_NE(cmd_vel, nullptr);
    EXPECT_EQ(cmd_vel->mcu_errors[1], 4u);
    EXPECT_EQ(cmd_vel->mcu_errors[5], 0u);
}

TEST_F(DiagnosticsNode, CountsFirstFrameSeqAsGaps)
{
    DiagnosticsFixture fixture("firstgap", RouterParams{});
    fixture.handshake();
    const std::vector<std::uint8_t> one{0x00, 0x00, 0x80, 0x3F};
    fixture.deliver_frame(kBattery, 3u, one);
    const Diagnostics diagnostics = fixture.snapshot();
    const TopicDiagnostics *battery = find_topic(diagnostics, kBattery);
    ASSERT_NE(battery, nullptr);
    EXPECT_EQ(battery->seq_gaps, 3u) << "the first frame after a handshake expects seq 0";
}

TEST_F(DiagnosticsNode, CountsSkippedMcuFramesAsGaps)
{
    DiagnosticsFixture fixture("gaps", RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.wait_until([&sub]() {return sub->get_publisher_count() > 0u;});
    const std::vector<std::uint8_t> one{0x00, 0x00, 0x80, 0x3F};
    fixture.deliver_frame(kBattery, 0u, one);
    fixture.deliver_frame(kBattery, 1u, one);
    fixture.deliver_frame(kBattery, 4u, one);
  // Delivery runs on background threads, so the test waits for every
  // sample instead of assuming one spin is enough.
    fixture.wait_until([&received]() {return received.size() >= 3u;});
    const Diagnostics diagnostics = fixture.snapshot();
    const TopicDiagnostics *battery = find_topic(diagnostics, kBattery);
    ASSERT_NE(battery, nullptr);
    EXPECT_EQ(battery->seq_gaps, 2u) << "seq 2 and 3 never arrived";
    EXPECT_EQ(received.size(), 3u) << "a gap is not an error and does not drop the frame";
}

TEST_F(DiagnosticsNode, RestartsGapCountAfterRehandshake)
{
    DiagnosticsFixture fixture("regap", RouterParams{});
    fixture.handshake();
    const std::vector<std::uint8_t> one{0x00, 0x00, 0x80, 0x3F};
    fixture.deliver_frame(kBattery, 0u, one);
    fixture.deliver_frame(kBattery, 2u, one);
    EXPECT_EQ(find_topic(fixture.snapshot(), kBattery)->seq_gaps, 1u);
    fixture.handshake(8u);
    fixture.deliver_frame(kBattery, 0u, one);
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_EQ(find_topic(diagnostics, kBattery)->seq_gaps, 1u)
        << "seq restarts at 0 after each handshake, so 0 arrives as expected";
}

TEST_F(DiagnosticsNode, CountsHelloWhileConnectedAsReset)
{
    DiagnosticsFixture fixture("reset", RouterParams{});
    fixture.handshake();
    EXPECT_EQ(fixture.snapshot().session_token, 1u);
    fixture.deliver_frame(kHelperControl, 9u, helper_hello(0u, 2u));
    Diagnostics mid = fixture.snapshot();
    EXPECT_EQ(mid.link_state, "handshaking");
    EXPECT_EQ(mid.resets, 1u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 10u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 11u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_EQ(diagnostics.resets, 1u);
    EXPECT_EQ(diagnostics.session_token, 2u) << "the new handshake assigns a fresh token";
}
TEST_F(DiagnosticsNode, ResetStormHoldsTheHandshakeAndReportsIt)
{
    DiagnosticsFixture fixture("storm", RouterParams{});
    fixture.handshake();
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    for (int i = 0; i < 11; ++i) {
      fixture.deliver_frame(kHelperControl, 9u, helper_hello(0u, 2u));
      fixture.deliver_frame(
        kHelperControl, 10u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
      fixture.deliver_frame(
        kHelperControl, 11u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
      fixture.advance(100u);
    }
    const Diagnostics held = fixture.snapshot();
    EXPECT_EQ(held.resets, 11u);
    EXPECT_TRUE(held.reset_hold) << "eleven resets inside a minute hold the handshake";
    EXPECT_GT(held.reset_hold_remaining_ms, 0);
    fixture.advance(61000u);
    fixture.deliver_frame(
      kHelperControl, 10u,
      helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(
      kHelperControl, 11u,
      helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    const Diagnostics calmed = fixture.snapshot();
    EXPECT_FALSE(calmed.reset_hold) << "the window drains and the hold lifts";
    EXPECT_EQ(calmed.link_state, "connected");
}
TEST_F(DiagnosticsNode, RefusedHelloKeepsBootWait)
{
    DiagnosticsFixture fixture("badhello", RouterParams{});
    EXPECT_EQ(fixture.snapshot().link_state, "boot_wait");
    std::vector<std::uint8_t> bad_version = helper_hello(7u, 2u);
    bad_version[1] = 0xFFu;
    fixture.deliver_frame(kHelperControl, 0u, bad_version);
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "boot_wait") << "a refused HELLO changes nothing";
    EXPECT_EQ(diagnostics.session_token, 0u);
    EXPECT_EQ(diagnostics.resets, 0u);
}
TEST_F(DiagnosticsNode, WrongVersionHelloLogsOnceAndReportsInDiagnostics)
{
    DiagnosticsFixture fixture("wrongversion", RouterParams{});
    std::vector<std::uint8_t> bad_version = helper_hello(7u, 0u);
    bad_version[1] = 99u;
    for (int i = 0; i < 10; ++i) {
    fixture.advance(500u);
    fixture.deliver_frame(kHelperControl, 0u, bad_version);
    }
    const std::vector<SessionLog> levels = fixture.log_levels_for("HELLO refused");
    ASSERT_EQ(levels.size(), 10u) << "every refusal still logs, at some level";
    EXPECT_EQ(
      std::count(levels.begin(), levels.end(), SessionLog::kError), 1) <<
      "the same reason logs at error only the first time";
    EXPECT_EQ(std::count(levels.begin(), levels.end(), SessionLog::kDebug), 9);
    const std::string expected = "HELLO refused: the MCU protocol version is 99, "
    "the host protocol version is " + std::to_string(R2S_PROTOCOL_VERSION);
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.handshake_refused, expected);
    const diagnostic_msgs::msg::DiagnosticArray message =
    diagnostics_message(diagnostics, "test_node", "");
    ASSERT_EQ(message.status.size(), 1u);
    EXPECT_EQ(message.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    bool found = false;
    for (const auto & value : message.status[0].values) {
    if (value.key == "handshake refused") {
      found = true;
      EXPECT_EQ(value.value, expected);
    }
    }
    EXPECT_TRUE(found) << "the diagnostics carry the refusal";
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 0u));
    const Diagnostics cleared = fixture.snapshot();
    EXPECT_EQ(cleared.link_state, "connected");
    EXPECT_TRUE(cleared.handshake_refused.empty()) << "an accepted HELLO clears the refusal";
    const diagnostic_msgs::msg::DiagnosticArray cleared_message =
    diagnostics_message(cleared, "test_node", "");
    for (const auto & value : cleared_message.status[0].values) {
    EXPECT_NE(value.key, "handshake refused");
    }
}

// Refusals dedupe by reason, not by message text: device values ride inside
// the text, so keying on the text grows without bound. Each loop below sends
// distinct invalid values for one reason; only the first per reason may log
// at ERROR while /diagnostics keeps tracking the latest refusal.
TEST_F(DiagnosticsNode, DistinctRefusalsLogOncePerReason)
{
    DiagnosticsFixture fixture("manyrefusals", RouterParams{});
    std::size_t sent = 0;
    const auto send = [&](std::vector<std::uint8_t> hello) {
        fixture.deliver_frame(kHelperControl, 0u, hello);
        ++sent;
    };
    for (int v = 0; v < 256; ++v) {
      if (v == R2S_PROTOCOL_VERSION) {
        continue;
      }
      std::vector<std::uint8_t> hello = helper_hello(7u, 0u);
      hello[1] = static_cast<std::uint8_t>(v);
      send(hello);
    }
    for (int m = 1; m < 256; ++m) {
      std::vector<std::uint8_t> hello = helper_hello(7u, 0u);
      hello[2] = static_cast<std::uint8_t>(m);
      send(hello);
    }
    for (const std::uint8_t features :
      {0x40u, 0x41u, 0x42u, 0x44u, 0x50u, 0x60u, 0x70u, 0x80u, 0xC0u, 0xC1u, 0xD4u,
        0xF7u})
    {
      send(helper_hello(7u, 0u, 512u, features));
    }
    for (const std::uint8_t count : {1u, 2u, 3u}) {
      std::vector<std::uint8_t> hello = helper_hello(7u, 0u);
      hello[17] = count;
      send(hello);
    }
    for (int i = 0; i < 1000; ++i) {
      const auto max_frame = static_cast<std::uint16_t>(65278 + (i % 258));
      send(helper_hello(7u, 0u, max_frame));
    }
    for (int i = 0; i < 4500; ++i) {
      std::vector<std::uint8_t> hello =
        helper_hello(7u, 0u, 512u, 0x00u, "n" + std::to_string(i));
      hello.push_back(0x00u);
      send(hello);
    }
    constexpr std::uint32_t kTicks = 4000u;
    for (std::uint32_t i = 0; i < kTicks; ++i) {
      const std::uint32_t tick_hz = 1001u + i * 1000u;
      std::vector<std::uint8_t> hello = helper_hello(7u, 0u);
      hello[11] = static_cast<std::uint8_t>(tick_hz & 0xFFu);
      hello[12] = static_cast<std::uint8_t>((tick_hz >> 8u) & 0xFFu);
      hello[13] = static_cast<std::uint8_t>((tick_hz >> 16u) & 0xFFu);
      hello[14] = static_cast<std::uint8_t>((tick_hz >> 24u) & 0xFFu);
      send(hello);
    }
    ASSERT_GT(sent, 10000u) << "the run holds over 10000 refused HELLOs";
    const std::vector<SessionLog> levels = fixture.log_levels_for("HELLO refused");
    ASSERT_EQ(levels.size(), sent) << "every refusal still logs, at some level";
    EXPECT_EQ(
      std::count(levels.begin(), levels.end(), SessionLog::kError), 6)
      << "the same reason logs at error only the first time";
    EXPECT_EQ(std::count(levels.begin(), levels.end(), SessionLog::kDebug), sent - 6u);
    const std::uint32_t last_tick = 1001u + (kTicks - 1u) * 1000u;
    const std::string expected = "HELLO refused: tick_hz " + std::to_string(last_tick) +
      " is not 1000 times a divisor of 10^6";
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.handshake_refused, expected);
    const diagnostic_msgs::msg::DiagnosticArray message =
    diagnostics_message(diagnostics, "test_node", "");
    bool found = false;
    for (const auto & value : message.status[0].values) {
    if (value.key == "handshake refused") {
      found = true;
      EXPECT_EQ(value.value, expected);
    }
    }
    EXPECT_TRUE(found) << "the diagnostics carry the latest refusal";
}

// The short-payload refusal has its own reason key, so repeats of a
// truncated HELLO stay at debug after the first error.
TEST_F(DiagnosticsNode, TruncatedHelloLogsOnce)
{
    DiagnosticsFixture fixture("shortrefusals", RouterParams{});
    const std::vector<std::uint8_t> full = helper_hello(7u, 2u);
    for (int i = 0; i < 5; ++i) {
    fixture.deliver_frame(kHelperControl, 0u,
                            std::vector<std::uint8_t>(full.begin(), full.begin() + 3u));
    }
    const std::vector<SessionLog> levels = fixture.log_levels_for("HELLO refused");
    ASSERT_EQ(levels.size(), 5u) << "every refusal still logs, at some level";
    EXPECT_EQ(std::count(levels.begin(), levels.end(), SessionLog::kError), 1)
      << "the same reason logs at error only the first time";
    EXPECT_EQ(fixture.snapshot().handshake_refused,
      "HELLO refused: the payload is shorter than its fields");
}

TEST_F(DiagnosticsNode, PortCloseClearsHandshakeRefused)
{
    DiagnosticsFixture fixture("refusedclose", RouterParams{});
    std::vector<std::uint8_t> bad_version = helper_hello(7u, 0u);
    bad_version[1] = 99u;
    fixture.deliver_frame(kHelperControl, 0u, bad_version);
    EXPECT_FALSE(fixture.snapshot().handshake_refused.empty());
    fixture.script_closed();
    fixture.poll_once();
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "disconnected");
    EXPECT_TRUE(diagnostics.handshake_refused.empty()) << "a port close clears the refusal";
}

TEST_F(DiagnosticsNode, LinkTimeoutRehandshakesWithoutReset)
{
    DiagnosticsFixture fixture("timeout", RouterParams{});
    fixture.handshake();
    fixture.advance(1999u);
    EXPECT_EQ(fixture.snapshot().link_state, "connected");
    fixture.advance(1u);
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state,
          "handshaking") << "silence past the timeout restarts the handshake";
    EXPECT_EQ(diagnostics.resets, 0u) << "a timeout is not an MCU reset";
    EXPECT_EQ(diagnostics.session_token, 1u) << "the token survives until the next READY";
}
TEST_F(DiagnosticsNode, ClosedTransportReportsDisconnected)
{
    DiagnosticsFixture fixture("dead", RouterParams{});
    fixture.handshake();
    EXPECT_EQ(fixture.snapshot().session_token, 1u);
    fixture.script_closed();
    fixture.poll_once();
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "disconnected");
    EXPECT_EQ(diagnostics.session_token, 1u) << "the token survives the drop";
    EXPECT_EQ(diagnostics.resets, 0u) << "a dead port is not an MCU reset";
}

TEST_F(DiagnosticsNode, StumbledHandshakeStillConnects)
{
    DiagnosticsFixture fixture("stumble", RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 2u));
    fixture.advance(2500u);
    EXPECT_EQ(fixture.snapshot().link_state, "handshaking");
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(5u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    EXPECT_EQ(fixture.snapshot().link_state, "handshaking") << "a refused TOPIC restarts the wait";
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 3u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_EQ(diagnostics.session_token, 1u);
    EXPECT_EQ(diagnostics.resets, 0u);
}

TEST_F(DiagnosticsNode, TruncatedHelloKeepsBootWait)
{
    DiagnosticsFixture fixture("shorthello", RouterParams{});
    const std::vector<std::uint8_t> full = helper_hello(7u, 2u);
    for (const std::size_t kept : {1u, 3u, 9u}) {
    ASSERT_LT(kept, full.size());
    fixture.deliver_frame(kHelperControl, 0u,
                              std::vector<std::uint8_t>(full.begin(), full.begin() + kept));
    EXPECT_EQ(fixture.snapshot().link_state, "boot_wait") << "a short HELLO is refused";
    }
    EXPECT_EQ(fixture.snapshot().session_token, 0u);
    fixture.deliver_frame(kHelperControl, 1u, full);
    fixture.advance(2500u);
    EXPECT_EQ(fixture.snapshot().link_state, "handshaking") << "the wait survives refusals";
}

TEST_F(DiagnosticsNode, MalformedTopicsDoNotStallTheWalk)
{
    DiagnosticsFixture fixture("badtopic", RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 2u));
    fixture.advance(2500u);
    EXPECT_EQ(fixture.snapshot().link_state, "handshaking");
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::vector<std::uint8_t> head{0x04u, 0u, kBattery, 0x00u};
    std::vector<std::uint8_t> short_hash = head;
    short_hash.insert(short_hash.end(), float_hash.begin(), float_hash.begin() + 3);
    std::vector<std::uint8_t> bad_varint = head;
    bad_varint.insert(bad_varint.end(), float_hash.begin(), float_hash.end());
    bad_varint.push_back(0x80u);
    std::vector<std::uint8_t> trailing =
    helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery");
    trailing.push_back(0x00u);
    const std::vector<std::vector<std::uint8_t>> malformed{
    {{0x04u}},
    {{0x04u, 0u}},
    head,
    short_hash,
    helper_topic(0u, 5u, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"),
    bad_varint,
    trailing,
    };
    for (const std::vector<std::uint8_t> & payload : malformed) {
    fixture.deliver_frame(kHelperControl, 2u, payload);
    EXPECT_EQ(fixture.snapshot().link_state, "handshaking") << "a refused TOPIC restarts the wait";
    }
    fixture.deliver_frame(
        kHelperControl, 3u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 4u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_EQ(diagnostics.session_token, 1u);
}

TEST_F(DiagnosticsNode, RepeatedHelloDuringWalkChangesNothing)
{
    DiagnosticsFixture fixture("repeat", RouterParams{});
    const std::vector<std::uint8_t> hello = helper_hello(7u, 2u);
    fixture.deliver_frame(kHelperControl, 0u, hello);
    fixture.advance(2500u);
    EXPECT_EQ(fixture.snapshot().link_state, "handshaking");
    fixture.deliver_frame(kHelperControl, 1u, hello);
    EXPECT_EQ(fixture.snapshot().link_state, "handshaking") << "the repeat answers nothing anew";
    EXPECT_EQ(fixture.snapshot().resets, 0u);
    fixture.handshake();
    EXPECT_EQ(fixture.snapshot().session_token, 1u);
}

TEST_F(DiagnosticsNode, RefusedTopicCarriesNoTraffic)
{
    DiagnosticsFixture fixture("nort", RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 2u));
    fixture.advance(2500u);
    const std::array<std::uint8_t, 8> zero_hash{};
    fixture.deliver_frame(kHelperControl, 1u,
                          helper_topic(0u, kBattery, 0x00u, zero_hash.data(), "nope/Missing",
          "battery"));
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    EXPECT_EQ(fixture.router().publisher_count(), 0u) << "a refused topic gets no route";
    EXPECT_EQ(fixture.router().subscription_count(), 1u);
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
  // No match wait: the refused topic has no publisher, so none can appear.
  // The structural fact is the missing route above; these spins only flush
  // anything already in flight.
    const std::vector<std::uint8_t> one{0x00, 0x00, 0x80, 0x3F};
    fixture.deliver_frame(kBattery, 3u, one);
    rclcpp::spin_some(fixture.node());
    rclcpp::spin_some(fixture.node());
    EXPECT_TRUE(received.empty()) << "frames on a refused topic go nowhere";
}

TEST_F(DiagnosticsNode, FrameBeforeHelloLeavesNoTrace)
{
    DiagnosticsFixture fixture("early", RouterParams{});
    const std::vector<std::uint8_t> one{0x00, 0x00, 0x80, 0x3F};
    fixture.deliver_frame(kBattery, 3u, one);
    EXPECT_EQ(fixture.snapshot().link_state, "boot_wait");
    fixture.handshake();
    fixture.deliver_frame(kBattery, 0u, one);
    const Diagnostics diagnostics = fixture.snapshot();
    const TopicDiagnostics *battery = find_topic(diagnostics, kBattery);
    ASSERT_NE(battery, nullptr);
    EXPECT_EQ(battery->seq_gaps, 0u) << "traffic before the handshake sets no expectation";
}

TEST_F(DiagnosticsNode, ShortHeartbeatIsIgnored)
{
    DiagnosticsFixture fixture("shorthb", RouterParams{});
    fixture.handshake();
    fixture.deliver_frame(kHeartbeat, 7u, {0x00u, 0x01u});
    const McuCounters counters = fixture.snapshot().mcu_counters;
    EXPECT_EQ(counters.rx_frames, 0u);
    EXPECT_EQ(counters.crc_errors, 0u);
    EXPECT_EQ(counters.rx_overflows, 0u);
    EXPECT_EQ(counters.dropped_frames, 0u);
    EXPECT_EQ(fixture.snapshot().link_state, "connected");
}

TEST_F(DiagnosticsNode, ThrowingFactoryStaysDisconnected)
{
    DiagnosticsFixture fixture("noport", RouterParams{},
    []() -> std::unique_ptr<Transport> {throw std::runtime_error("no port");});
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "disconnected") << "a throwing open counts as no port";
    EXPECT_EQ(diagnostics.session_token, 0u);
}

TEST_F(DiagnosticsNode, SilentWalkRetriesTopicReq)
{
    DiagnosticsFixture fixture("retry", RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 2u));
    for (int i = 0; i < 4; ++i) {
    fixture.advance(800u);
    }
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "handshaking") << "an unanswered walk starts over";
    EXPECT_EQ(diagnostics.resets, 0u);
    EXPECT_EQ(diagnostics.session_token, 7u) << "the MCU echo is kept until READY assigns one";
}

TEST_F(DiagnosticsNode, ReportsKeepLatestReplacementAsDrop)
{
    RouterParams params;
    DiagnosticsFixture fixture("latest", params);
    fixture.handshake_full(7u, 0x05u);
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    fixture.wait_until([&pub]() {return pub->get_subscription_count() > 0u;});
    geometry_msgs::msg::Twist first;
    first.linear.x = 1.0;
    pub->publish(first);
    rclcpp::spin_some(fixture.node());
    geometry_msgs::msg::Twist second;
    second.linear.x = 2.0;
    pub->publish(second);
    fixture.wait_until([&fixture]() {return fixture.router().dropped(kCmdVel) >= 1u;});
    const Diagnostics diagnostics = fixture.snapshot();
    const TopicDiagnostics *cmd_vel = find_topic(diagnostics, kCmdVel);
    ASSERT_NE(cmd_vel, nullptr);
    EXPECT_EQ(cmd_vel->dropped, 1u) << "the replaced message is counted";
}

TEST_F(DiagnosticsNode, ReportsQueueOverflowAsDrop)
{
    DiagnosticsFixture fixture("queue", RouterParams{});
    fixture.handshake(7u);
    auto pub =
    fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel",
          rclcpp::QoS(10).best_effort());
    fixture.wait_until([&pub]() {return pub->get_subscription_count() > 0u;});
  // No poll runs between the batches, so the scheduler queues every batch;
  // the bound is the default depth of 10. Each batch waits for its own
  // arrival first, so a slow match fails loudly instead of skewing the
  // count.
    int submitted = 0;
    for (int batch = 0; batch < 3; ++batch) {
    for (int i = 0; i < 5; ++i) {
      geometry_msgs::msg::Twist twist;
      pub->publish(twist);
      ++submitted;
    }
    fixture.wait_until([&fixture, submitted]() {
        return fixture.router().queued(kCmdVel) + fixture.router().dropped(kCmdVel) ==
               static_cast<std::size_t>(submitted);
        });
    }
    const Diagnostics diagnostics = fixture.snapshot();
    const TopicDiagnostics *cmd_vel = find_topic(diagnostics, kCmdVel);
    ASSERT_NE(cmd_vel, nullptr);
    EXPECT_EQ(cmd_vel->dropped, 5u) << "a queued topic past its bound drops the oldest";
}

TEST_F(DiagnosticsNode, ReportsTimeSyncOncePongsAnswerTheBurst)
{
    DiagnosticsFixture fixture("sync", RouterParams{});
    fixture.handshake_full(7u, 0x01u, 0x01u);
  // Eight PONGs, 2 ms after each burst PING, the 1 MHz tick stamped at the
  // arrival, so the round trip is symmetric: PING k leaves at 2500 + 50 k,
  // once the handshake ends at the boot wait's expiry.
    for (std::uint8_t k = 0; k < 8; ++k) {
    fixture.advance(k == 0 ? 2u : 48u);
    if (k != 0) {
      fixture.advance(2u);
    }
    std::vector<std::uint8_t> pong{0x02u, k};
    const std::uint32_t tick = (2501u + 50u * k) * 1000u;
    for (int shift = 0; shift < 32; shift += 8) {
      pong.push_back(static_cast<std::uint8_t>((tick >> shift) & 0xFFu));
    }
    fixture.deliver_frame(0x01u, k, pong);
    }
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_TRUE(diagnostics.time_sync_available);
    EXPECT_EQ(diagnostics.time_offset_ns, 0);
    EXPECT_EQ(diagnostics.time_drift_ppm, 0);
    EXPECT_EQ(diagnostics.time_round_trip_ns, 2000000);
}

TEST_F(DiagnosticsNode, CountsCoalescedControlFrames)
{
    DiagnosticsFixture fixture("coalesced", RouterParams{});
    fixture.handshake();
    EXPECT_EQ(fixture.snapshot().control_coalesced, 0u);
  // Wedged writes with MCU heartbeats keeping the link alive: six host
  // heartbeats collapse into one slot, and the H8 snapshot counts the five
  // the newer replaced.
    fixture.block_writes();
    for (std::uint8_t seq = 0; seq < 6; ++seq) {
    fixture.advance(500u);
    fixture.deliver_frame(kHeartbeat, seq, heartbeat_payload(0u, 0u, 0u, 0u));
    }
    const Diagnostics diagnostics = fixture.snapshot();
    EXPECT_EQ(diagnostics.link_state, "connected");
    EXPECT_EQ(diagnostics.control_coalesced, 5u);
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

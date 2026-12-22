// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// One hostile device per test: the bridge under floods, storms and lies,
// asserting the documented resource bound holds while the attack runs.
// Session tests drive the fake link on the manual clock; router tests run
// a real node with real type support. Every test is deterministic: fixed
// counts, fixed clocks, no wall time.
// covers: SES-15, SES-30, SES-37, SES-44, CTL-13, CTL-18, PAR-11, SVR-11
// covers: ACT-10, LOG-1, LOG-6
#include <gtest/gtest.h>

#include <rcl/rcl.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fake_transport.hpp"
#include "frame_helpers.hpp"
#include "manual_clock.hpp"
#include "spin_helper.hpp"
#include "r2s_bridge/router.hpp"
#include "r2s_bridge/session.hpp"
#include "rosidl_runtime_c/type_hash.h"

extern "C" {
#include "r2s/r2s_crc.h"
#include "r2s/r2s_rcobs.h"
}

namespace r2s_bridge
{
namespace test
{
namespace
{

constexpr std::uint8_t kControl = 0u;
constexpr std::uint8_t kLogTopic = 2u;
constexpr std::uint8_t kParamsTopic = 3u;
constexpr std::uint8_t kServicesTopic = 7u;
constexpr std::uint8_t kActionsTopic = 8u;
constexpr std::uint8_t kParamDeclare = 0x02u;
constexpr std::uint8_t kParamStatus = 0x04u;
constexpr std::uint8_t kSvcDeclare = 0x02u;
constexpr std::uint8_t kActDeclare = 0x02u;

// One HELLO payload with every field under the test's control.
std::vector<std::uint8_t> hostile_hello(
  std::uint32_t token, std::uint8_t topics, std::uint8_t version, std::uint8_t mode,
  std::uint8_t features, std::uint16_t max_frame, std::uint32_t tick_hz,
  std::uint8_t param_count, std::uint8_t service_count, std::uint8_t action_count,
  const std::string & node_name)
{
  std::vector<std::uint8_t> p{0x02u, version, mode};
  const auto put_le = [&p](std::uint32_t value, int bytes) {
      for (int i = 0; i < bytes; ++i) {
        p.push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xFFu));
      }
    };
  put_le(token, 4);
  put_le(max_frame, 2);
  put_le(515, 2);
  put_le(tick_hz, 4);
  p.push_back(features);
  p.push_back(topics);
  p.push_back(param_count);
  p.push_back(service_count);
  p.push_back(action_count);
  p.push_back(static_cast<std::uint8_t>(node_name.size()));
  p.insert(p.end(), node_name.begin(), node_name.end());
  return p;
}

// A compliant HELLO announcing the given walks.
std::vector<std::uint8_t> hostile_good_hello(
  std::uint32_t token, std::uint8_t topics, std::uint8_t features, std::uint8_t params = 0u,
  std::uint8_t services = 0u, std::uint8_t actions = 0u)
{
  return hostile_hello(
    token, topics, 5u, 0u, features, 512u, 1000000u, params, services, actions, "node");
}

// One TOPIC payload announcing a Float32 topic the resolver accepts.
std::vector<std::uint8_t> hostile_topic(std::uint8_t index, std::uint8_t topic_id)
{
  std::vector<std::uint8_t> p{0x04u, index, topic_id, 0x00u};
  for (std::uint8_t i = 0; i < 8u; ++i) {
    p.push_back(i);
  }
  const std::string type = "std_msgs/msg/Float32";
  p.push_back(static_cast<std::uint8_t>(type.size()));
  p.insert(p.end(), type.begin(), type.end());
  const std::string name = "t" + std::to_string(topic_id);
  p.push_back(static_cast<std::uint8_t>(name.size()));
  p.insert(p.end(), name.begin(), name.end());
  return p;
}

// One bool PARAM_DECLARE with a distinct name per index.
std::vector<std::uint8_t> hostile_param_declare(std::uint8_t index)
{
  const std::string name = "p" + std::to_string(index);
  std::vector<std::uint8_t> p{kParamDeclare, index, 0x00u, 0x00u};
  p.push_back(static_cast<std::uint8_t>(name.size()));
  p.insert(p.end(), name.begin(), name.end());
  p.push_back(0x01u);
  return p;
}

// One SVC_DECLARE the test resolver accepts.
std::vector<std::uint8_t> hostile_svc_declare(std::uint8_t index)
{
  const std::string name = "s" + std::to_string(index);
  const std::string type = "std_srvs/srv/Trigger";
  std::vector<std::uint8_t> p{kSvcDeclare, index, 0x00u};
  for (std::uint8_t i = 0; i < 8u; ++i) {
    p.push_back(i);
  }
  p.push_back(static_cast<std::uint8_t>(type.size()));
  p.insert(p.end(), type.begin(), type.end());
  p.push_back(static_cast<std::uint8_t>(name.size()));
  p.insert(p.end(), name.begin(), name.end());
  return p;
}

// One ACT_DECLARE the test resolver accepts.
std::vector<std::uint8_t> hostile_act_declare(std::uint8_t index)
{
  const std::string name = "a" + std::to_string(index);
  const std::string type = "tf2_msgs/action/LookupTransform";
  std::vector<std::uint8_t> p{kActDeclare, index};
  for (std::uint8_t i = 0; i < 8u; ++i) {
    p.push_back(i);
  }
  p.push_back(static_cast<std::uint8_t>(type.size()));
  p.insert(p.end(), type.begin(), type.end());
  p.push_back(static_cast<std::uint8_t>(name.size()));
  p.insert(p.end(), name.begin(), name.end());
  return p;
}

// One MCU log line payload.
std::vector<std::uint8_t> hostile_log(const std::string & text)
{
  std::vector<std::uint8_t> payload{20u, static_cast<std::uint8_t>(text.size())};
  payload.insert(payload.end(), text.begin(), text.end());
  payload.push_back(0u);
  return payload;
}

// The session opens the test's own fake, so one fixture drives the whole
// attack on its own link. It never closes that fake.
class HostileLink final : public Transport
{
public:
  explicit HostileLink(FakeTransport & inner)
  : inner_(inner)
  {
  }
  IoResult read(std::uint8_t *buffer, std::size_t capacity) override
  {
    return inner_.read(buffer, capacity);
  }
  IoResult write(const std::uint8_t *data, std::size_t size) override
  {
    return inner_.write(data, size);
  }
  void close() override
  {
  }
  int native_handle() const override
  {
    return inner_.native_handle();
  }

private:
  FakeTransport & inner_;
};

// A session over the fake link with a counting log sink: every test polls
// through here, so the per-poll log maximum is measured, not assumed.
class HostileFixture
{
public:
  explicit HostileFixture(
    SessionConfig config = SessionConfig(), SessionEvents events = SessionEvents())
  : config_(config)
  {
    SessionEvents counting = std::move(events);
    counting.log = [this, user = std::move(counting.log)](
      SessionLog level, const std::string & text) {
        ++lines_this_poll_;
        ++log_lines_;
        if (level == SessionLog::kError) {
          ++error_lines_;
        }
        if (user) {
          user(level, text);
        }
      };
    session_ = std::make_unique<Session>(
      config_, clock_, clock_,
      [this]() {return std::unique_ptr<Transport>(new HostileLink(transport_));},
      [](const TopicInfo &) {return std::uint8_t{0};}, std::move(counting),
      [](const ServiceInfo &) {return kServiceStatusOk;},
      [](const ActionInfo &) {return kActionStatusOk;});
  }

  void poll_once()
  {
    lines_this_poll_ = 0u;
    session_->poll();
    ++polls_;
    max_this_poll_ = std::max(max_this_poll_, lines_this_poll_);
  }

  void advance_ms(std::uint32_t ms)
  {
    for (std::uint32_t i = 0; i < ms; ++i) {
      clock_.advance(std::chrono::milliseconds(1));
      poll_once();
    }
  }

  void deliver(const std::vector<std::uint8_t> & decoded)
  {
    transport_.script_read(helper_wire_of(helper_with_check(decoded)));
    poll_once();
  }

  void deliver_frame(
    std::uint8_t topic_id, std::uint8_t seq, const std::vector<std::uint8_t> & payload)
  {
    std::vector<std::uint8_t> decoded{topic_id, seq};
    decoded.insert(decoded.end(), payload.begin(), payload.end());
    deliver(decoded);
  }

  const Session & session() const
  {
    return *session_;
  }
  std::size_t polls() const
  {
    return polls_;
  }
  std::size_t log_lines() const
  {
    return log_lines_;
  }
  std::size_t error_lines() const
  {
    return error_lines_;
  }
  std::size_t max_this_poll() const
  {
    return max_this_poll_;
  }

private:
  SessionConfig config_;
  ManualClock clock_;
  FakeTransport transport_;
  std::unique_ptr<Session> session_;
  std::size_t polls_ = 0u;
  std::size_t log_lines_ = 0u;
  std::size_t error_lines_ = 0u;
  std::size_t lines_this_poll_ = 0u;
  std::size_t max_this_poll_ = 0u;
};

// A storm of 10,000 HELLOs cycling seven distinct invalid shapes: the
// refusal set holds one entry per reason and each reason logs at error
// once, whatever values the device puts in.
// covers: SES-15
TEST(HostileHelloStorm, RefusalsStayBoundedToOneEntryPerReason)
{
  SessionConfig config;
  config.expected_node_name = "node";
  HostileFixture fixture(config);
  const std::vector<std::vector<std::uint8_t>> shapes = {
    {0x02u},
    hostile_hello(1u, 0u, 1u, 0u, 0x00u, 512u, 1000000u, 0u, 0u, 0u, "node"),
    hostile_hello(1u, 0u, 5u, 1u, 0x00u, 512u, 1000000u, 0u, 0u, 0u, "node"),
    hostile_hello(1u, 0u, 5u, 0u, 0x40u, 512u, 1000000u, 0u, 0u, 0u, "node"),
    hostile_hello(1u, 0u, 5u, 0u, 0x00u, 512u, 1000000u, 2u, 0u, 0u, "node"),
    hostile_hello(1u, 0u, 5u, 0u, 0x00u, 512u, 1500u, 0u, 0u, 0u, "node"),
    hostile_hello(1u, 0u, 5u, 0u, 0x00u, 65278u, 1000000u, 0u, 0u, 0u, "node"),
  };
  for (std::size_t i = 0; i < 10000u; ++i) {
    if (i % 8u == 7u) {
      fixture.deliver_frame(
        kControl, 0u,
        hostile_hello(1u, 0u, 5u, 0u, 0x00u, 512u, 1000000u, 0u, 0u, 0u, "other"));
    } else {
      fixture.deliver_frame(kControl, 0u, shapes[i % shapes.size()]);
    }
  }
  EXPECT_EQ(fixture.session().state(), SessionState::kBootWait);
  EXPECT_FALSE(fixture.session().seen_hello());
  EXPECT_EQ(fixture.session().hello_refusal_reasons(), 7u);
  EXPECT_EQ(fixture.error_lines(), 7u) << "one error line per refusal reason";
  EXPECT_EQ(fixture.log_lines(), 10000u) << "one line per refused HELLO, none lost";
}

// A device that never ends the parameter walk: the walk holds at most the
// configured cap mid-handshake and READY never goes out.
// covers: SES-44, PAR-11
TEST(HostileParamFlood, WalkStaysCappedMidHandshake)
{
  SessionConfig config;
  config.time_sync_enabled = false;
  config.max_params = 3;
  HostileFixture fixture(config);
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 1u, 0x04u, 200u));
  fixture.advance_ms(2500);
  fixture.deliver_frame(kControl, 1u, hostile_topic(0u, 0x10u));
  for (std::uint16_t i = 0; i < 300u; ++i) {
    fixture.deliver_frame(
      kParamsTopic, static_cast<std::uint8_t>(i),
      hostile_param_declare(static_cast<std::uint8_t>(i)));
    EXPECT_LE(fixture.session().walk_collected().params, 3u) << "after DECLARE " << i;
  }
  EXPECT_EQ(fixture.session().state(), SessionState::kHandshaking);
  EXPECT_TRUE(fixture.session().params().empty()) << "no READY commits the walk";
}

// A device repeating one DECLARE a thousand times: the index collects
// once and the walk still completes.
// covers: PAR-11
TEST(HostileDuplicateStorm, CollectsTheIndexOnce)
{
  SessionConfig config;
  config.time_sync_enabled = false;
  HostileFixture fixture(config);
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 1u, 0x04u, 200u));
  fixture.advance_ms(2500);
  fixture.deliver_frame(kControl, 1u, hostile_topic(0u, 0x10u));
  for (std::uint16_t i = 0; i < 1000u; ++i) {
    fixture.deliver_frame(kParamsTopic, static_cast<std::uint8_t>(i), hostile_param_declare(0u));
    EXPECT_LE(fixture.session().walk_collected().params, 1u) << "after repeat " << i;
  }
  fixture.deliver_frame(kParamsTopic, 0u, {kParamStatus, 0x00u, 0x01u, 0x01u});
  EXPECT_EQ(fixture.session().state(), SessionState::kConnected);
  ASSERT_EQ(fixture.session().params().size(), 1u);
  EXPECT_LE(fixture.max_this_poll(), 8u) << "one repeat logs at most a warning";
}

// A device that never ends the service walk: the walk holds at most the
// configured cap and READY never goes out.
// covers: SES-44, SVR-11
TEST(HostileServiceFlood, WalkStaysCappedMidHandshake)
{
  SessionConfig config;
  config.time_sync_enabled = false;
  config.max_services = 2;
  HostileFixture fixture(config);
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 1u, 0x48u, 0u, 200u));
  fixture.advance_ms(2500);
  fixture.deliver_frame(kControl, 1u, hostile_topic(0u, 0x10u));
  for (std::uint16_t i = 0; i < 200u; ++i) {
    fixture.deliver_frame(
      kServicesTopic, static_cast<std::uint8_t>(i),
      hostile_svc_declare(static_cast<std::uint8_t>(i)));
    EXPECT_LE(fixture.session().walk_collected().services, 2u) << "after DECLARE " << i;
  }
  EXPECT_EQ(fixture.session().state(), SessionState::kHandshaking);
  EXPECT_TRUE(fixture.session().services().empty()) << "no READY commits the walk";
}

// A device that never ends the action walk: the walk holds at most the
// configured cap and READY never goes out.
// covers: SES-44, ACT-10
TEST(HostileActionFlood, WalkStaysCappedMidHandshake)
{
  SessionConfig config;
  config.time_sync_enabled = false;
  config.max_actions = 2;
  HostileFixture fixture(config);
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 1u, 0x88u, 0u, 0u, 200u));
  fixture.advance_ms(2500);
  fixture.deliver_frame(kControl, 1u, hostile_topic(0u, 0x10u));
  for (std::uint16_t i = 0; i < 200u; ++i) {
    fixture.deliver_frame(
      kActionsTopic, static_cast<std::uint8_t>(i),
      hostile_act_declare(static_cast<std::uint8_t>(i)));
    EXPECT_LE(fixture.session().walk_collected().actions, 2u) << "after DECLARE " << i;
  }
  EXPECT_EQ(fixture.session().state(), SessionState::kHandshaking);
  EXPECT_TRUE(fixture.session().actions().empty()) << "no READY commits the walk";
}

// A HELLO announcing two topics while the device sends three hundred: the
// walk ends at the announced count and completes.
// covers: CTL-18
TEST(HostileTopicCountLie, WalkEndsAtTheAnnouncedCount)
{
  SessionConfig config;
  config.time_sync_enabled = false;
  HostileFixture fixture(config);
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 2u, 0x00u));
  fixture.advance_ms(2500);
  for (std::uint16_t i = 0; i < 300u; ++i) {
    fixture.deliver_frame(
      kControl, static_cast<std::uint8_t>(i + 1u),
      hostile_topic(static_cast<std::uint8_t>(i), static_cast<std::uint8_t>(0x10u + i)));
    EXPECT_LE(fixture.session().walk_collected().topics, 2u) << "after TOPIC " << i;
  }
  EXPECT_EQ(fixture.session().state(), SessionState::kConnected);
  EXPECT_EQ(fixture.session().topics().size(), 2u);
}

// A device rebooting fifteen times in under two seconds: the reset storm
// holds the re-handshake with backoff instead of walking at once.
// covers: SES-37
TEST(HostileResetStorm, HoldsTheRehandshake)
{
  HostileFixture fixture;
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 0u, 0x00u));
  fixture.advance_ms(2600);
  ASSERT_EQ(fixture.session().state(), SessionState::kConnected);
  for (std::uint16_t i = 0; i < 15u; ++i) {
    fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 0u, 0x00u));
    fixture.advance_ms(100);
  }
  EXPECT_GE(fixture.session().resets(), 11u);
  EXPECT_TRUE(fixture.session().reset_hold()) << "past ten resets a minute the walk holds";
  EXPECT_GT(fixture.session().reset_hold_remaining_ms(), 0);
}

// Two thousand oversize frames on a connected link: the link survives and
// no poll logs past the per-poll bound.
// covers: FRM-12
TEST(HostileJumboFlood, LinkSurvivesThousandsOfOversizeFrames)
{
  SessionConfig config;
  config.time_sync_enabled = false;
  HostileFixture fixture(config);
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 0u, 0x00u));
  fixture.advance_ms(2600);
  ASSERT_EQ(fixture.session().state(), SessionState::kConnected);
  const std::vector<std::uint8_t> big(600u, 0xAAu);
  for (std::uint16_t i = 0; i < 2000u; ++i) {
    fixture.deliver_frame(4u, static_cast<std::uint8_t>(i), big);
  }
  EXPECT_EQ(fixture.session().state(), SessionState::kConnected);
  EXPECT_LE(fixture.max_this_poll(), 8u) << "no poll logs past the per-poll bound";
}

// Two hundred MCU log lines in two simulated seconds: the session forwards
// at most the per-second cap and reports the rest in one summary.
// covers: LOG-1, LOG-6
TEST(HostileLogFlood, ForwardsAtMostThePerSecondCap)
{
  SessionConfig config;
  config.time_sync_enabled = false;
  SessionEvents events;
  std::size_t forwarded = 0u;
  std::size_t summaries = 0u;
  events.mcu_log = [&forwarded, &summaries](SessionLog, const std::string & text) {
      ++forwarded;
      if (text.find("suppressed") != std::string::npos) {
        ++summaries;
      }
    };
  HostileFixture fixture(config, events);
  fixture.deliver_frame(kControl, 0u, hostile_good_hello(1u, 0u, 0x00u));
  fixture.advance_ms(2600);
  ASSERT_EQ(fixture.session().state(), SessionState::kConnected);
  for (std::uint16_t i = 0; i < 200u; ++i) {
    fixture.deliver_frame(kLogTopic, static_cast<std::uint8_t>(i), hostile_log("flood"));
    fixture.advance_ms(10);
  }
  EXPECT_EQ(forwarded, 41u) << "twenty lines a second plus one summary";
  EXPECT_EQ(summaries, 1u);
}

// The router half of the hostile suite drives a real node with real type
// support, so a hostile link meets the same routes production serves.
constexpr std::uint8_t kBattery = 16u;
constexpr std::uint8_t kCmdVel = 17u;

std::array<std::uint8_t, 8> hostile_installed_hash(const std::string & type)
{
  const auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
  const rosidl_message_type_support_t *handle =
    rclcpp::get_message_typesupport_handle(type, "rosidl_typesupport_cpp", *library);
  const rosidl_type_hash_t *hash = handle->get_type_hash_func(handle);
  std::array<std::uint8_t, 8> out{};
  std::copy(hash->value, hash->value + 8u, out.begin());
  return out;
}

class HostileRouterFixture
{
public:
  HostileRouterFixture(const std::string & name, RouterParams params)
  : node_(std::make_shared<rclcpp::Node>(name, "robot1"))
  {
    NodeServiceInterfaces node_services;
    node_services.base = node_->get_node_base_interface();
    node_services.graph = node_->get_node_graph_interface();
    node_services.services = node_->get_node_services_interface();
    router_ = std::make_unique<Router>(
      node_->get_node_topics_interface(),
      [this]() {return std::unique_ptr<Transport>(new HostileLink(transport_));},
      clock_, clock_, std::move(params),
      [this](SessionLog, const std::string &) {++lines_this_poll_;},
      SessionConfig{},
      [this](SessionLog, const std::string &) {++lines_this_poll_;},
      node_->get_node_parameters_interface(), node_services);
  }

  void poll_once()
  {
    lines_this_poll_ = 0u;
    router_->poll();
    ++polls_;
    max_this_poll_ = std::max(max_this_poll_, lines_this_poll_);
  }

  void advance_ms(std::uint32_t ms)
  {
    for (std::uint32_t i = 0; i < ms; ++i) {
      clock_.advance(std::chrono::milliseconds(1));
      poll_once();
    }
  }

  void deliver_frame(
    std::uint8_t topic_id, std::uint8_t seq, const std::vector<std::uint8_t> & payload)
  {
    std::vector<std::uint8_t> decoded{topic_id, seq};
    decoded.insert(decoded.end(), payload.begin(), payload.end());
    transport_.script_read(helper_wire_of(helper_with_check(decoded)));
    poll_once();
  }

  void block_link()
  {
    transport_.limit_write(0u);
  }

  void allow_link()
  {
    transport_.limit_write(1000000u);
  }

  // Answers the walk with a Float32 publisher "battery" and a Twist
  // subscription "cmd_vel", then waits out the handshake.
  void handshake(std::uint8_t cmd_vel_flags = 0x01u)
  {
    const std::array<std::uint8_t, 8> float_hash =
      hostile_installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> twist_hash =
      hostile_installed_hash("geometry_msgs/msg/Twist");
    deliver_frame(kControl, 0u, helper_hello(7u, 2u));
    if (router_->diagnostics().link_state == "boot_wait") {
      advance_ms(2500);
    }
    deliver_frame(
      kControl, 1u,
      helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    advance_ms(300);
    deliver_frame(
      kControl, 2u,
      helper_topic(
        1u, kCmdVel, cmd_vel_flags, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    advance_ms(300);
  }

  Router & router()
  {
    return *router_;
  }
  rclcpp::Node::SharedPtr node()
  {
    return node_;
  }
  std::size_t max_this_poll() const
  {
    return max_this_poll_;
  }

private:
  FakeTransport transport_;
  ManualClock clock_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<Router> router_;
  std::size_t polls_ = 0u;
  std::size_t lines_this_poll_ = 0u;
  std::size_t max_this_poll_ = 0u;
};

class HostileRouterNode : public ::testing::Test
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
};

// Fifty host-to-MCU publishes against a blocked link: every topic queue
// holds at most its depth and the excess is dropped and counted.
// covers: SES-30
TEST_F(HostileRouterNode, FloodedQueuesStayWithinDepth)
{
  RouterParams params;
  params.qos_depth = 3u;
  HostileRouterFixture fixture("hostile_queue_flood", params);
  fixture.handshake();
  ASSERT_EQ(fixture.router().diagnostics().link_state, "connected");
  ASSERT_EQ(fixture.router().diagnostics().topics.size(), 2u);
  ASSERT_EQ(fixture.router().subscription_count(), 1u);
  fixture.block_link();
  auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  // The ROS pairing is wall-clock async while the clocks here are manual:
  // publish until a take lands, so the flood below measures the queue and
  // not discovery.
  int waited = 0;
  while (fixture.router().queued(kCmdVel) == 0u && waited < 200) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = 1.0;
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance_ms(5);
    ++waited;
  }
  ASSERT_GT(fixture.router().queued(kCmdVel), 0u) << "the ROS pairing never came up";
  for (int round = 0; round < 5; ++round) {
    for (int i = 0; i < 10; ++i) {
      geometry_msgs::msg::Twist twist;
      twist.linear.x = 1.0;
      pub->publish(twist);
    }
    spin_node(fixture.node());
    fixture.advance_ms(5);
  }
  EXPECT_LE(fixture.router().queued(kCmdVel), 3u);
  EXPECT_GT(fixture.router().dropped(kCmdVel), 0u) << "the excess is dropped and counted";
  EXPECT_LE(fixture.max_this_poll(), 8u) << "no poll logs past the per-poll bound";
  fixture.allow_link();
  fixture.advance_ms(500);
  EXPECT_EQ(fixture.router().queued(kCmdVel), 0u) << "the link drains after the flood";
}

// Five hundred frames no route serves on a connected link: the route set
// does not move and no poll logs past the per-poll bound.
// covers: CTL-13
TEST_F(HostileRouterNode, FramesOutsideARouteAreIgnored)
{
  RouterParams params;
  params.qos_depth = 3u;
  HostileRouterFixture fixture("hostile_garbage", params);
  fixture.handshake();
  ASSERT_EQ(fixture.router().diagnostics().link_state, "connected");
  const std::size_t publishers = fixture.router().publisher_count();
  const std::size_t subscriptions = fixture.router().subscription_count();
  for (std::uint16_t i = 0; i < 500u; ++i) {
    const std::uint8_t seq = static_cast<std::uint8_t>(i);
    if (i % 3u == 0u) {
      fixture.deliver_frame(100u, seq, {0x01u, 0x02u, 0x03u});
    } else if (i % 3u == 1u) {
      fixture.deliver_frame(kBattery, seq, {0x00u});
    } else {
      fixture.deliver_frame(kControl, seq, {0x09u, 0x09u, 0x09u});
    }
  }
  EXPECT_EQ(fixture.router().diagnostics().link_state, "connected");
  EXPECT_EQ(fixture.router().publisher_count(), publishers);
  EXPECT_EQ(fixture.router().subscription_count(), subscriptions);
  EXPECT_LE(fixture.max_this_poll(), 8u) << "no poll logs past the per-poll bound";
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

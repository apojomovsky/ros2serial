// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The router between the MCU's topics and the ROS graph: remapping,
// QoS depth, paced host-to-MCU traffic and converted payloads both ways,
// through a real node with a scripted link and real type support.
// covers: SES-16, SES-18, SES-20, SES-27, SES-31, SES-36, SES-38, SES-39, FRM-11
// covers: LOG-1, LOG-2
#include <gtest/gtest.h>

#include <rcl/rcl.h>
#include <rcl_action/rcl_action.h>

#include <action_msgs/srv/cancel_goal.h>
#include <rosidl_runtime_c/service_type_support_struct.h>
#include <rosidl_runtime_c/string_functions.h>
#include <std_srvs/srv/trigger.h>
#include <tf2_msgs/action/lookup_transform.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <action_msgs/msg/goal_status_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/srv/set_camera_info.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/action/lookup_transform.hpp>

#include "frame_helpers.hpp"
#include "manual_clock.hpp"
#include "slot_guard.hpp"
#include "spin_helper.hpp"
#include "r2s_bridge/action_types.hpp"
#include "r2s_bridge/converter.hpp"
#include "r2s_bridge/link_waitable.hpp"
#include "r2s_bridge/router.hpp"
#include "rosidl_runtime_c/type_hash.h"

namespace r2s_bridge
{
namespace test
{
namespace
{

constexpr std::uint8_t kBattery = 16u;
constexpr std::uint8_t kCmdVel = 17u;
constexpr std::uint8_t kEchoVel = 18u;
constexpr std::uint8_t kParamsTopic = 3u;
constexpr std::uint8_t kAckTopic = 6u;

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

std::array<std::uint8_t, 8> installed_service_hash(const std::string & type)
{
  const auto library = rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp");
  const rosidl_service_type_support_t *handle =
    rclcpp::get_service_typesupport_handle(type, "rosidl_typesupport_cpp", *library);
  const rosidl_type_hash_t *hash = handle->get_type_hash_func(handle);
  std::array<std::uint8_t, 8> out{};
  std::copy(hash->value, hash->value + 8u, out.begin());
  return out;
}

// Declared here for the budget tests above; defined with the action tests.
std::array<std::uint8_t, 8> installed_action_hash(const std::string & type);

constexpr std::uint8_t kServicesTopic = 7u;

bool logged_has(const std::vector<std::string> & logged, const std::string & part)
{
  return std::any_of(logged.begin(), logged.end(),
           [&part](const std::string & line) {return line.find(part) != std::string::npos;});
}

class RouterFixture
{
public:
  RouterFixture(
    const std::string & name, rclcpp::NodeOptions options, RouterParams params,
    std::uint16_t max_frame = 512u, bool with_mcu_sink = true,
    SessionConfig session_config = SessionConfig(), bool with_node_params = true,
    bool with_node_services = true)
  : max_frame_(max_frame), node_(std::make_shared<rclcpp::Node>(name, "robot1", options))
  {
    LogSink mcu_sink;
    if (with_mcu_sink) {
      mcu_sink = [this](SessionLog level, const std::string & text) {
          mcu_.emplace_back(level, text);
        };
    }
    NodeServiceInterfaces node_services;
    if (with_node_services) {
      node_services.base = node_->get_node_base_interface();
      node_services.graph = node_->get_node_graph_interface();
      node_services.services = node_->get_node_services_interface();
    }
    router_ = std::make_unique<Router>(
      node_->get_node_topics_interface(),
      [this]() {return std::unique_ptr<Transport>(new HelperLink(transport_));},
      clock_,
      clock_,
      std::move(params),
      [this](SessionLog, const std::string & text) {
        logged_.push_back(text);
      },
      std::move(session_config),
      std::move(mcu_sink),
      with_node_params ? node_->get_node_parameters_interface() : nullptr,
      std::move(node_services));
  }

  void block_link()
  {
    transport_.limit_write(0u);
  }

  void allow_link()
  {
    transport_.limit_write(1000000u);
  }

  void script_closed()
  {
    transport_.script_read(IoStatus::kClosed);
  }

  // Opens the fake link again, the way a reconnect's own port arrives.
  void reopen_link()
  {
    transport_.reopen();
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

  // One router pass with the link clock held still. A wall wait that only
  // watches ROS delivery must not spend the fake-time budget, or a fast
  // machine burns past the link timeout and drops a live link.
  void poll_holding_clock()
  {
    router_->poll();
  }

  void deliver_frame(
    std::uint8_t topic_id, std::uint8_t seq,
    const std::vector<std::uint8_t> & payload)
  {
    script_frame(topic_id, seq, payload);
    router_->poll();
  }

  void script_frame(
    std::uint8_t topic_id, std::uint8_t seq,
    const std::vector<std::uint8_t> & payload)
  {
    std::vector<std::uint8_t> decoded{topic_id, seq};
    decoded.insert(decoded.end(), payload.begin(), payload.end());
    transport_.script_read(helper_wire_of(helper_with_check(decoded)));
  }

  // Answers what the session asks until CONNECTED: a Float32 publisher
  // "battery" and a Twist subscription "cmd_vel", with an optional String
  // topic "log_text" in either direction.
  static constexpr std::uint8_t kLogText = 18u;
  void handshake(
    std::uint8_t cmd_vel_flags = 0x01u, std::uint32_t token = 7u, bool with_log_text = false,
    std::uint8_t log_text_flags = 0x00u, std::uint16_t frame_cap = 0u)
  {
    const std::uint16_t cap = frame_cap == 0u ? max_frame_ : frame_cap;
    deliver_frame(kHelperControl, 0u, helper_hello(token, with_log_text ? 3u : 2u, cap));
    advance_past_boot_wait();
    expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    deliver_frame(
            kHelperControl, 1u,
            helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
            "battery"));
    expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    deliver_frame(kHelperControl, 2u,
                      helper_topic(1u, kCmdVel, cmd_vel_flags, twist_hash.data(),
            "geometry_msgs/msg/Twist",
                                   "cmd_vel"));
    if (with_log_text) {
      expect_topic_req(2u);
      const std::array<std::uint8_t, 8> string_hash = installed_hash("std_msgs/msg/String");
      deliver_frame(kHelperControl, 3u,
                          helper_topic(2u, kLogText, log_text_flags, string_hash.data(),
                                       "std_msgs/msg/String", "log_text"));
    }
    drain();
    const bool log_is_pub = with_log_text && (log_text_flags & 0x01u) == 0u;
    EXPECT_EQ(router_->publisher_count(), log_is_pub ? 2u : 1u);
    EXPECT_EQ(router_->subscription_count(), with_log_text && !log_is_pub ? 2u : 1u);
  }

  std::vector<std::uint8_t> hello_two()
  {
    return helper_hello(7u, 2u, max_frame_);
  }

  // One drained unit, decoded, with its CRC checked.
  std::vector<std::uint8_t> expect_one_frame()
  {
    const std::vector<std::vector<std::uint8_t>> units = drain();
    EXPECT_EQ(units.size(), 1u);
    if (units.size() != 1u) {
      return {};
    }
    const std::vector<std::uint8_t> decoded = checked_decode(units[0]);
    return decoded;
  }

  std::vector<std::uint8_t> checked_decode(const std::vector<std::uint8_t> & unit)
  {
    const std::vector<std::uint8_t> decoded = helper_decode_unit(unit);
    EXPECT_FALSE(decoded.empty()) << "the capture is not rCOBS";
    if (decoded.size() < 4u) {
      return {};
    }
    const std::uint16_t check = static_cast<std::uint16_t>(r2s_crc16_update_buf(
            R2S_CRC16_INIT, decoded.data(), static_cast<std::uint16_t>(decoded.size() - 2u)));
    EXPECT_EQ(static_cast<std::uint8_t>(check & 0xFFu), decoded[decoded.size() - 2u]);
    EXPECT_EQ(static_cast<std::uint8_t>(check >> 8u), decoded[decoded.size() - 1u]);
    return decoded;
  }

  // The drained units, so the caller can read the STATUS the answered
  // TOPIC leaves next to the following REQ. Existing callers ignore it.
  std::vector<std::vector<std::uint8_t>> expect_topic_req(std::uint8_t index)
  {
    // An answered TOPIC leaves its STATUS next to the following REQ.
    const std::vector<std::vector<std::uint8_t>> units = drain();
    EXPECT_FALSE(units.empty());
    if (units.empty()) {
      return units;
    }
    const std::vector<std::uint8_t> decoded = checked_decode(units.back());
    EXPECT_GE(decoded.size(), 4u);
    if (decoded.size() < 4u) {
      return units;
    }
    EXPECT_EQ(decoded[0], kHelperControl);
    EXPECT_EQ(decoded[2], 0x03u) << "a TOPIC_REQ";
    EXPECT_EQ(decoded[3], index);
    return units;
  }

  void expect_param_req(std::uint8_t index)
  {
    const std::vector<std::vector<std::uint8_t>> units = drain();
    ASSERT_FALSE(units.empty());
    const std::vector<std::uint8_t> decoded = checked_decode(units.back());
    ASSERT_GE(decoded.size(), 4u);
    EXPECT_EQ(decoded[0], 0x03u);
    EXPECT_EQ(decoded[2], 0x01u) << "a PARAM_REQ";
    EXPECT_EQ(decoded[3], index);
  }

  // One decoded PARAM_SET per parameter index among the drained units.
  struct WireSet
  {
    std::uint8_t rel;
    std::vector<std::uint8_t> value;
  };
  std::map<std::uint8_t, WireSet> param_sets()
  {
    std::map<std::uint8_t, WireSet> out;
    for (const auto & unit : drain()) {
      const std::vector<std::uint8_t> decoded = checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u) {
        out[decoded[4]] =
          WireSet{decoded[3], std::vector<std::uint8_t>(decoded.begin() + 5, decoded.end() - 2)};
      }
    }
    return out;
  }

  // One connected router with the handshake's parameters: led, rate,
  // gain, label and read-only ro with the defaults the tests assert.
  // Without the full table only "led" is announced; with long_label the
  // label default is 200 bytes. Returns the writes the handshake's last
  // step left: READY and whatever the parameters layer pushed, so the
  // caller can inspect them.
  std::vector<std::vector<std::uint8_t>> handshake_with_params(
    std::uint32_t token = 7u, bool full = true,
    bool led_i64 = false,
    bool long_label = false, bool narrow = false,
    const std::string & node_name = "node")
  {
    deliver_frame(kHelperControl, 0u,
      helper_hello(token, 2u, max_frame_, narrow ? 0x14u : 0x04u, node_name));
    advance_past_boot_wait();
    expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    deliver_frame(
            kHelperControl, 1u,
            helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
            "battery"));
    expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    deliver_frame(
            kHelperControl, 2u,
            helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist",
            "cmd_vel"));
    expect_param_req(0u);
    if (led_i64) {
      deliver_frame(kParamsTopic, 0u,
                          helper_declare(0u, 0x01u, 0x00u, "led",
        {0x03u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u}));
    } else {
      deliver_frame(kParamsTopic, 0u, helper_declare(0u, 0x00u, 0x00u, "led", {0x01u}));
    }
    expect_param_req(1u);
    if (!full) {
      deliver_frame(kParamsTopic, 1u, {0x04u, 0x00u, 0x01u, 0x01u});
      return drain();
    }
    deliver_frame(kParamsTopic, 1u,
                      helper_declare(1u, 0x01u, 0x00u, "rate",
      {0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u}));
    expect_param_req(2u);
    deliver_frame(kParamsTopic, 2u,
                      helper_declare(2u, 0x02u, 0x00u, "gain",
      {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0xF8u, 0x3Fu}));
    expect_param_req(3u);
    if (long_label) {
      std::vector<std::uint8_t> wide{0xC8u, 0x01u};
      wide.insert(wide.end(), 200u, 'x');
      deliver_frame(kParamsTopic, 3u, helper_declare(3u, 0x03u, 0x00u, "label", wide));
    } else {
      deliver_frame(kParamsTopic, 3u, helper_declare(3u, 0x03u, 0x00u, "label", {0x02u, 'h', 'i'}));
    }
    expect_param_req(4u);
    deliver_frame(
            kParamsTopic, 4u,
            helper_declare(4u, 0x01u, 0x01u, "ro",
      {0x07u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u}));
    expect_param_req(5u);
    deliver_frame(kParamsTopic, 5u, helper_declare(5u, 0x00u, 0x00u, "", {0x01u}));
    expect_param_req(6u);
    deliver_frame(kParamsTopic, 6u, {0x04u, 0x00u, 0x06u, 0x01u});
    return drain();
  }

  // One handshake announcing `count` bool parameters named
  // prefix + index, ending the walk with unknown index.
  void handshake_with_named_params(
    std::uint32_t token, const std::string & prefix, std::size_t count)
  {
    deliver_frame(kHelperControl, 0u, helper_hello(token, 2u, max_frame_, 0x04u));
    advance_past_boot_wait();
    expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    deliver_frame(
            kHelperControl, 1u,
            helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
            "battery"));
    expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    deliver_frame(kHelperControl, 2u,
                      helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(),
            "geometry_msgs/msg/Twist",
                                   "cmd_vel"));
    for (std::size_t i = 0u; i < count; ++i) {
      const std::uint8_t index = static_cast<std::uint8_t>(i);
      expect_param_req(index);
      deliver_frame(kParamsTopic, index,
                          helper_declare(index, 0x00u, 0x00u, prefix + std::to_string(i),
        {0x01u}));
    }
    expect_param_req(static_cast<std::uint8_t>(count));
    deliver_frame(kParamsTopic, static_cast<std::uint8_t>(count),
      {0x04u, 0x00u, static_cast<std::uint8_t>(count), 0x01u});
    drain();
  }

  std::vector<std::vector<std::uint8_t>> drain()
  {
    std::vector<std::uint8_t> all;
    for (const auto & write : transport_.writes()) {
      all.insert(all.end(), write.begin(), write.end());
    }
    transport_.discard_writes();
    return helper_units_of(all);
  }

  Router & router()
  {
    return *router_;
  }
  rclcpp::Node::SharedPtr node()
  {
    return node_;
  }

  // A handshake announcing one served Trigger "reset" and one called
  // Trigger "trigger", with the installed hashes.
  void handshake_with_services()
  {
    deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    advance_past_boot_wait();
    deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "reset"));
    deliver_frame(kServicesTopic, 1u,
      helper_service_declare(1u, 0x01u, hash.data(), "std_srvs/srv/Trigger", "trigger"));
    deliver_frame(kServicesTopic, 2u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x02u, 0x01u});
  }
  const std::vector<std::string> & logged() const
  {
    return logged_;
  }
  const std::vector<std::pair<SessionLog, std::string>> & mcu_logged() const
  {
    return mcu_;
  }

private:
  // First, so it is destroyed last: the router below holds the only slot.
  SlotLeakGuard leak_guard_;
  std::uint16_t max_frame_;
  FakeTransport transport_;
  ManualClock clock_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<Router> router_;
  std::vector<std::string> logged_;
  std::vector<std::pair<SessionLog, std::string>> mcu_;
};

class RouterNode : public ::testing::Test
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

// One handshake the creation budget cannot serve at once ([SES-39]): the
// table holds count fresh topics, all with valid names and types, so past
// the sixty the first handshake leaves unspent, the last ones wait without
// a route until the budget refills. Back-to-back with the previous
// handshake, so no refill runs between the two.
void handshake_with_budget_overflow(RouterFixture & fixture, int count)
{
  const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
  fixture.deliver_frame(kHelperControl, 0u,
    helper_hello(8u, static_cast<std::uint8_t>(count)));
  fixture.advance_past_boot_wait();
  for (int i = 0; i < count; ++i) {
    fixture.deliver_frame(kHelperControl, static_cast<std::uint8_t>(1u + i),
      helper_topic(static_cast<std::uint8_t>(i), static_cast<std::uint8_t>(16u + i), 0x00u,
        float_hash.data(), "std_msgs/msg/Float32", "fill" + std::to_string(i)));
  }
  fixture.drain();
}

rclcpp::NodeOptions remapped()
{
  return rclcpp::NodeOptions().arguments({"--ros-args", "-r", "battery:=power/battery"});
}

std::map<std::string, std::string> topic_map(rclcpp::Node::SharedPtr node)
{
  std::map<std::string, std::string> out;
  for (const auto &[name, types] : node->get_topic_names_and_types()) {
    if (!types.empty()) {
      out[name] = types[0];
    }
  }
  return out;
}

TEST_F(RouterNode, RemappingAppliesToTheMcuTopics)
{
    RouterFixture fixture("remap", remapped(), RouterParams{});
    fixture.handshake();
    const std::map<std::string, std::string> topics = topic_map(fixture.node());
    EXPECT_EQ(topics.count("/robot1/power/battery"), 1u) << "the launch remapping renames battery";
    auto cmd_vel = topics.find("/robot1/cmd_vel");
    ASSERT_NE(cmd_vel, topics.end());
    EXPECT_EQ(cmd_vel->second, "geometry_msgs/msg/Twist");
}

TEST_F(RouterNode, QosDepthSetsHistoryDepth)
{
    RouterParams params;
    params.qos_depth = 7;
    RouterFixture fixture("qos", remapped(), params);
    fixture.handshake(0x09u);
    const std::optional<rclcpp::QoS> pub_qos = fixture.router().endpoint_qos(kBattery);
    ASSERT_TRUE(pub_qos.has_value());
    EXPECT_EQ(pub_qos->history(), rclcpp::HistoryPolicy::KeepLast);
    EXPECT_EQ(pub_qos->depth(), 7u);
    EXPECT_EQ(pub_qos->reliability(), rclcpp::ReliabilityPolicy::BestEffort);
    const std::optional<rclcpp::QoS> sub_qos = fixture.router().endpoint_qos(kCmdVel);
    ASSERT_TRUE(sub_qos.has_value());
    EXPECT_EQ(sub_qos->history(), rclcpp::HistoryPolicy::KeepLast);
    EXPECT_EQ(sub_qos->depth(), 7u) << "the reliable flag selects reliable delivery";
    EXPECT_EQ(sub_qos->reliability(), rclcpp::ReliabilityPolicy::Reliable);
    EXPECT_FALSE(fixture.router().endpoint_qos(18u).has_value()) << "no such topic is routed";
}

TEST(QosOverrides, ParsesReliableBestEffortAndTransientLocal)
{
    const auto parsed = parse_qos_overrides(
    {"battery=reliable", "cmd_vel=best_effort,transient_local", "echo=reliable,transient_local"});
    ASSERT_EQ(parsed.size(), 3u);
    EXPECT_TRUE(parsed.at("battery").reliable);
    EXPECT_FALSE(parsed.at("battery").transient_local);
    EXPECT_FALSE(parsed.at("cmd_vel").reliable);
    EXPECT_TRUE(parsed.at("cmd_vel").transient_local);
    EXPECT_TRUE(parsed.at("echo").reliable);
    EXPECT_TRUE(parsed.at("echo").transient_local);
}

TEST(QosOverrides, MalformedEntriesThrowNamingTheEntry)
{
    for (const std::string & entry :
    {"battery", "=reliable", "battery=", "battery=bogus", "battery=reliable,latched",
      "battery=reliable,", "battery=transient_local", "battery=reliable,reliable",
        "battery=reliable,transient_local,transient_local"}) {
    try {
      parse_qos_overrides({entry});
      FAIL() << "entry should throw: " << entry;
    } catch (const std::invalid_argument & error) {
      EXPECT_NE(std::string(error.what()).find(entry), std::string::npos) << entry;
    }
    }
}

TEST(QosOverrides, DuplicateTopicThrowsNamingTheEntry)
{
    try {
    parse_qos_overrides({"battery=reliable", "battery=best_effort"});
    FAIL() << "a duplicate topic should throw";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("battery=best_effort"), std::string::npos);
    }
}

// covers: SES-42
TEST(NamesAllow, ParsesDirectionNameAndType)
{
    const auto parsed = parse_names_allow(
    {"pub:battery:std_msgs/msg/Float32", "sub:cmd_vel:geometry_msgs/msg/Twist",
      "srv:reset:std_srvs/srv/Trigger", "cli:trigger:std_srvs/srv/Trigger",
      "act:spin:tf2_msgs/action/LookupTransform"});
    ASSERT_EQ(parsed.size(), 5u);
    EXPECT_EQ(parsed[0].direction, "pub");
    EXPECT_EQ(parsed[0].name, "battery");
    EXPECT_EQ(parsed[0].type, "std_msgs/msg/Float32");
    EXPECT_EQ(parsed[4].direction, "act");
    EXPECT_EQ(parsed[4].name, "spin");
    EXPECT_EQ(parsed[4].type, "tf2_msgs/action/LookupTransform");
}

// covers: SES-42
TEST(NamesAllow, MalformedEntriesThrowNamingTheEntry)
{
    for (const std::string & entry :
    {"battery", "pub:battery", "pub:battery:std_msgs/msg/Float32:extra",
      ":battery:std_msgs/msg/Float32", "pub::std_msgs/msg/Float32", "pub:battery:",
      "fly:battery:std_msgs/msg/Float32", "pub:/battery:std_msgs/msg/Float32",
      "pub:rosout:std_msgs/msg/String"}) {
    try {
      parse_names_allow({entry});
      FAIL() << "entry should throw: " << entry;
    } catch (const std::invalid_argument & error) {
      EXPECT_NE(std::string(error.what()).find(entry), std::string::npos) << entry;
    }
    }
}

TEST_F(RouterNode, QosOverrideSetsPublisherReliabilitySes31)
{
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"battery=reliable"});
    RouterFixture fixture("qos_pub_override", remapped(), params);
    fixture.handshake();
    const std::optional<rclcpp::QoS> qos = fixture.router().endpoint_qos(kBattery);
    ASSERT_TRUE(qos.has_value());
    EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::Reliable);
    EXPECT_EQ(qos->durability(), rclcpp::DurabilityPolicy::Volatile);
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u);
    EXPECT_TRUE(logged_has(fixture.logged(), "battery"));
    EXPECT_TRUE(logged_has(fixture.logged(), "reliable"));
    for (const auto & topic : fixture.router().diagnostics().topics) {
    if (topic.topic_name == "battery") {
      EXPECT_EQ(topic.reliability, "reliable");
      EXPECT_EQ(topic.durability, "volatile");
    }
    }
}

TEST_F(RouterNode, QosOverrideSetsSubscriptionReliabilityAndDurabilitySes31)
{
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"cmd_vel=best_effort,transient_local"});
    RouterFixture fixture("qos_sub_override", remapped(), params);
    fixture.handshake(0x09u);
    const std::optional<rclcpp::QoS> qos = fixture.router().endpoint_qos(kCmdVel);
    ASSERT_TRUE(qos.has_value());
    EXPECT_EQ(qos->reliability(), rclcpp::ReliabilityPolicy::BestEffort);
    EXPECT_EQ(qos->durability(), rclcpp::DurabilityPolicy::TransientLocal);
    const auto snapshot = fixture.router().diagnostics();
    bool found = false;
    for (const auto & topic : snapshot.topics) {
    if (topic.topic_name == "cmd_vel") {
      found = true;
      EXPECT_EQ(topic.reliability, "best_effort");
      EXPECT_EQ(topic.durability, "transient_local");
    }
    if (topic.topic_name == "battery") {
      EXPECT_EQ(topic.reliability, "best_effort");
      EXPECT_EQ(topic.durability, "volatile");
    }
    }
    EXPECT_TRUE(found);
}

TEST_F(RouterNode, IncompatibleQosWarningNamesTopicAndFix)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn", remapped(), RouterParams{});
    fixture.handshake();
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [](const std_msgs::msg::Float32 &) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "incompatible") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    ASSERT_TRUE(logged_has(fixture.logged(), "incompatible"));
    EXPECT_TRUE(logged_has(fixture.logged(), "battery"));
    EXPECT_TRUE(logged_has(fixture.logged(), "best_effort"));
    EXPECT_TRUE(logged_has(fixture.logged(), "reliable"));
    EXPECT_TRUE(logged_has(fixture.logged(), "qos.overrides"));
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=reliable"));
    for (int i = 0; i < 20; ++i) {
    spin_node(fixture.node());
    }
    int warnings = 0;
    for (const std::string & line : fixture.logged()) {
    if (line.find("incompatible") != std::string::npos) {
      ++warnings;
    }
    }
    EXPECT_EQ(warnings, 1) << "the warning fires once per topic and remote pair";
}

TEST_F(RouterNode, IncompatibleQosWarningOnSubscriptionRoute)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn_sub", remapped(), RouterParams{});
    fixture.handshake(0x09u);
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10).best_effort());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "cmd_vel=best_effort") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "incompatible"));
    EXPECT_TRUE(logged_has(fixture.logged(), "cmd_vel=best_effort"));
}

TEST_F(RouterNode, IncompatibleWarningsFireForBothRouteDirections)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn_both", remapped(), RouterParams{});
    fixture.handshake(0x09u);
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [](const std_msgs::msg::Float32 &) {});
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10).best_effort());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (
    !(logged_has(fixture.logged(), "battery=reliable") &&
    logged_has(fixture.logged(), "cmd_vel=best_effort")) &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=reliable"))
      << "the publisher route warns";
    EXPECT_TRUE(logged_has(fixture.logged(), "cmd_vel=best_effort"))
      << "the subscription route warns with the same count and policy";
    int warnings = 0;
    for (const std::string & line : fixture.logged()) {
    if (line.find("incompatible QoS:") != std::string::npos) {
      ++warnings;
    }
    }
    EXPECT_GE(warnings, 2);
}

TEST_F(RouterNode, IncompatibleDurabilityWarningSuggestsTransientLocal)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterFixture fixture("qos_warn_dur", remapped(), RouterParams{});
    fixture.handshake();
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort().transient_local(),
    [](const std_msgs::msg::Float32 &) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "battery=best_effort,transient_local") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "incompatible QoS durability"));
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=best_effort,transient_local"));
}

TEST_F(RouterNode, IncompatibleWarningWithOverrideSet)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"battery=best_effort"});
    RouterFixture fixture("qos_warn_override", remapped(), params);
    fixture.handshake();
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).reliable(),
    [](const std_msgs::msg::Float32 &) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "battery=reliable") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "battery=reliable"));
}

TEST_F(RouterNode, IncompatibleSubscriptionDurabilityWarning)
{
    const char * rmw_env = std::getenv("RMW_IMPLEMENTATION");
    if (rmw_env != nullptr && std::string(rmw_env) == "rmw_zenoh_cpp") {
    GTEST_SKIP() << "rmw_zenoh_cpp does not support the incompatible QoS event";
    }
    RouterParams params;
    params.qos_overrides = parse_qos_overrides({"cmd_vel=best_effort,transient_local"});
    RouterFixture fixture("qos_warn_sub_dur", remapped(), params);
    fixture.handshake(0x09u);
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10).best_effort());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!logged_has(fixture.logged(), "'cmd_vel=best_effort'") &&
      std::chrono::steady_clock::now() < deadline) {
    spin_node(fixture.node());
    }
    EXPECT_TRUE(logged_has(fixture.logged(), "incompatible QoS durability"));
    EXPECT_TRUE(logged_has(fixture.logged(), "'cmd_vel=best_effort'"));
}

TEST_F(RouterNode, McuToHostForwardsTheConvertedMessage)
{
    RouterFixture fixture("up", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
  // The bridge publishes best effort on this topic ([SES-31]), so the
  // probe subscribes best effort too; a reliable probe would never match.
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u);
    EXPECT_FLOAT_EQ(received[0], 1.5F);
}

TEST_F(RouterNode, HostToMcuSendsThePackedMessage)
{
    RouterFixture fixture("down", remapped(), RouterParams{});
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist twist;
    twist.linear.x = 1.0;
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
    ASSERT_GE(decoded.size(), 4u);
    EXPECT_EQ(decoded[0], kCmdVel);
    EXPECT_EQ(decoded[1], 0u) << "the first frame on a topic carries seq 0";
    std::vector<std::uint8_t> want{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0x3F};
    want.resize(48u, 0x00u);
    EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 2u, decoded.end() - 2u), want);
}

// While the session is not CONNECTED, host-to-MCU frames never reach the
// wire: every queued payload is dropped and counted per topic ([SES-36]).
// covers: SES-36
TEST_F(RouterNode, HostToMcuFramesAreDroppedWhileNotConnected)
{
    RouterFixture fixture("drop_nc", remapped(), RouterParams{});
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    const auto publish_one = [&]() {
      geometry_msgs::msg::Twist twist;
      twist.linear.x = 1.0;
      pub->publish(twist);
      spin_node(fixture.node());
    };
    const auto user_frames = [&](const std::vector<std::vector<std::uint8_t>> & units) {
      std::size_t count = 0;
      for (const auto & unit : units) {
        const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
        if (!decoded.empty() && decoded[0] == kCmdVel) {
          ++count;
        }
      }
      return count;
    };
    const auto finish_walk = [&]() {
      const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
      fixture.deliver_frame(
              kHelperControl, 1u,
              helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
              "battery"));
      fixture.expect_topic_req(1u);
      const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
      fixture.deliver_frame(
              kHelperControl, 2u,
              helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist",
              "cmd_vel"));
      fixture.drain();
    };
    const auto finish_handshake = [&](std::uint32_t token) {
      fixture.deliver_frame(kHelperControl, 0u, helper_hello(token, 2u));
      fixture.advance_past_boot_wait();
      fixture.expect_topic_req(0u);
      finish_walk();
    };
    // HANDSHAKING: a frame queued before the reset and one published during
    // the walk both drain without a send.
    publish_one();
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(8u, 2u));
    fixture.advance_past_boot_wait();
    ASSERT_EQ(fixture.router().diagnostics().link_state, "handshaking");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "no user frame goes out while handshaking";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 1u);
    EXPECT_EQ(fixture.router().dropped(kCmdVel), 0u) << "the pacer count stays separate";
    publish_one();
    fixture.advance(1u);
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "a publish during the walk drains too";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 2u);
    // The walk still completes: no HELLO the dropped frames would have
    // provoked restarts it.
    finish_walk();
    EXPECT_EQ(fixture.router().diagnostics().link_state, "connected");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "nothing queued before READY leaks out after it";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 2u);
    EXPECT_EQ(fixture.router().diagnostics().topics.size(), 2u);
    // BOOT_WAIT: the port drops, the reconnect reopens it, and a publish in
    // the wait drains the same way.
    publish_one();
    fixture.script_closed();
    fixture.router().poll();
    ASSERT_EQ(fixture.router().diagnostics().link_state, "disconnected");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "no user frame goes out on the way down";
    fixture.reopen_link();
    fixture.advance(1500u);
    ASSERT_EQ(fixture.router().diagnostics().link_state, "boot_wait");
    publish_one();
    fixture.advance(1u);
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "no user frame goes out while boot waiting";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 4u);
    finish_handshake(9u);
    EXPECT_EQ(fixture.router().diagnostics().link_state, "connected");
    EXPECT_EQ(user_frames(fixture.drain()), 0u) << "nothing queued before READY leaks out after it";
    EXPECT_EQ(fixture.router().not_connected_dropped(kCmdVel), 4u);
}

// Wires a kick waitable that runs the transmit half: the subscription and
// service callbacks trigger it, and the hand-driven wait set below proves
// the wakeup instead of a poll loop's output.
struct KickHarness
{
  explicit KickHarness(RouterFixture & fixture)
  : kick(std::make_shared<LinkWaitable>(
      fixture.node()->get_node_base_interface()->get_context(),
        [&fixture]() {fixture.router().transmit();}))
  {
    kick->watch(-1);
    fixture.router().set_kick([this]() {
        kicked = true;
        kick->trigger();
    });
  }
  // Atomic: the action waker fires the kick from its helper thread, while
  // the subscription and service callbacks fire it on the spinning thread.
  std::atomic<bool> kicked{false};
  std::shared_ptr<LinkWaitable> kick;
};

// Runs the kick's waitable by hand and asserts it fired: no timer runs here,
// so the executor could only have woken for the kick.
void fire_kick(KickHarness & harness)
{
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  EXPECT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);
  EXPECT_EQ(rcl_wait_set_clear(&wait_set), RCL_RET_OK);
  harness.kick->add_to_wait_set(wait_set);
  EXPECT_EQ(rcl_wait(&wait_set, 0), RCL_RET_OK) << "the kick must wake the executor";
  EXPECT_TRUE(harness.kick->is_ready(wait_set));
  harness.kick->execute(harness.kick->take_data());
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// Spins until the ROS arrival kicks the transmit path, or the wait expires:
// discovery still needs a turn before the first callback runs.
bool spin_until_kicked(RouterFixture & fixture, KickHarness & harness)
{
  const auto start = std::chrono::steady_clock::now();
  while (!harness.kicked && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    spin_node(fixture.node());
  }
  return harness.kicked;
}

// A ROS message on an idle link must reach the wire without waiting for
// the timer: the subscription hands the pacer the message and kicks the
// transmit path, so the frame leaves on the kick instead of the next pass.
TEST_F(RouterNode, TransmitServesRosArrivalsWithNoTimerPass)
{
  RouterFixture fixture("kick", remapped(), RouterParams{});
  fixture.handshake();
  KickHarness harness(fixture);
  auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 1.0;
  pub->publish(twist);
  ASSERT_TRUE(spin_until_kicked(fixture, harness))
      << "the subscription must kick the transmit path";
  fire_kick(harness);
  const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
  ASSERT_GE(decoded.size(), 4u);
  EXPECT_EQ(decoded[0], kCmdVel);
  EXPECT_EQ(decoded[1], 0u) << "the first frame on a topic carries seq 0";
}

// The generic subscription hands the router a const serialized message,
// the only callback form a newer rclcpp accepts without a deprecation: a
// CDR message published raw from a const pointer must still reach the wire.
TEST_F(RouterNode, RoutesAConstSerializedMessageToTheWire)
{
  RouterFixture fixture("const_cdr", remapped(), RouterParams{});
  fixture.handshake();
  KickHarness harness(fixture);
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 1.0;
  auto cdr = std::make_shared<rclcpp::SerializedMessage>();
  rclcpp::Serialization<geometry_msgs::msg::Twist>().serialize_message(&twist, cdr.get());
  const std::shared_ptr<const rclcpp::SerializedMessage> message = cdr;
  auto pub = fixture.node()->create_generic_publisher(
    "cmd_vel", "geometry_msgs/msg/Twist", rclcpp::QoS(10));
  pub->publish(*message);
  ASSERT_TRUE(spin_until_kicked(fixture, harness))
      << "the const serialized message must reach the router";
  fire_kick(harness);
  const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
  ASSERT_GE(decoded.size(), 4u);
  EXPECT_EQ(decoded[0], kCmdVel);
  EXPECT_EQ(decoded[1], 0u) << "the first frame on a topic carries seq 0";
}

// A ROS service call on an idle link must reach the wire without waiting
// for the timer: the service callback enqueues the call and kicks the
// transmit path, so the pump sends it on the kick instead of the next pass.
TEST_F(RouterNode, TransmitPumpsQueuedServiceCallsWithNoTimerPass)
{
  RouterFixture fixture("kick_svc", remapped(), RouterParams{});
  fixture.handshake_with_services();
  KickHarness harness(fixture);
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(spin_until_kicked(fixture, harness)) << "the service must kick the transmit path";
  fire_kick(harness);
  bool found = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
      decoded[2] == kHelperSvcRequest)
    {
      found = true;
    }
  }
  EXPECT_TRUE(found) << "the REQUEST must reach the wire on the kick";
}

// The readiness wakeup enters here, not through poll(): the bytes must reach
// their publisher with no timer pass, or every arrival would wait for one.
TEST_F(RouterNode, ReceiveForwardsArrivalsWithNoTimerPass)
{
    RouterFixture fixture("wake", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.script_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    ASSERT_TRUE(fixture.router().receive()) << "the arrival is work the callback must do";
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u);
    EXPECT_FLOAT_EQ(received[0], 1.5F);
    EXPECT_FALSE(fixture.router().receive()) << "a drained link reports nothing to do";
}

// A quiet link costs one read: the executor must be able to sleep again
// instead of running the receive path until the timer returns.
TEST_F(RouterNode, ReceiveReportsNothingOnAQuietLink)
{
    RouterFixture fixture("quiet", remapped(), RouterParams{});
    fixture.handshake();
    EXPECT_FALSE(fixture.router().receive());
}

TEST_F(RouterNode, BadPayloadLogsTheTopicAndField)
{
    RouterFixture fixture("bad", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a truncated payload is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "battery")) << "the drop names the topic";
    EXPECT_TRUE(logged_has(fixture.logged(), "data")) << "the drop names the field path";
}

TEST_F(RouterNode, TrailingBytesLogged)
{
    RouterFixture fixture("trail", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F, 0xFF});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a payload with trailing bytes is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "battery")) << "the drop names the topic";
}

TEST_F(RouterNode, BadVarintLogged)
{
    RouterFixture fixture("varint", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true);
    std::vector<std::string> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::String>(
        "log_text", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::String & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(RouterFixture::kLogText, 0u, {0x80, 0x00});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a malformed length is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
}

TEST_F(RouterNode, NulInStringLoggedWithFieldPath)
{
    RouterFixture fixture("nul", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true);
    std::vector<std::string> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::String>(
        "log_text", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::String & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(RouterFixture::kLogText, 0u, {0x03, 0x61, 0x00, 0x62});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a string with NUL is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
    EXPECT_TRUE(logged_has(fixture.logged(), "data")) << "the drop names the field path";
}

TEST_F(RouterNode, OverlongRosStringDropped)
{
    RouterFixture fixture("long", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true, 0x01u);
    auto pub = fixture.node()->create_publisher<std_msgs::msg::String>("log_text", 10);
    std_msgs::msg::String text;
    text.data = std::string(70000, 'x');
    pub->publish(text);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(fixture.drain().empty()) << "an overlong string never goes out";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, BadNameTopicGetsNoRoute)
{
    RouterFixture fixture("badname", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist",
          "not a topic name"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kCmdVel && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an invalid name gets TOPIC_STATUS 3 before any endpoint exists";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "an invalid name gets no route";
    EXPECT_TRUE(logged_has(fixture.logged(), "not a topic name")) << "the refusal names the topic";
}

TEST_F(RouterNode, UnknownTypeTopicGetsNoRoute)
{
    RouterFixture fixture("unknowntype", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> zero{};
    fixture.deliver_frame(kHelperControl, 2u,
                          helper_topic(1u, kCmdVel, 0x01u, zero.data(), "nope/msg/Nope", "nope"));
    fixture.drain();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "an unknown type gets no route";
    EXPECT_TRUE(logged_has(fixture.logged(), "nope")) << "the refusal names the topic";
}

// covers: CTL-13
TEST_F(RouterNode, DuplicateIdMixedDirectionsKeepsTheFirstRoute)
{
    RouterFixture fixture("dupid", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kBattery, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "the repeated id answers TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u)
      << "the repeated id gets no second route";
    EXPECT_EQ(fixture.router().diagnostics().endpoint_creations, 1u)
      << "one route made, so the scheduler holds one entry";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice")) << "the refusal names the repeat";
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u) << "the first route still decodes its own type";
    EXPECT_FLOAT_EQ(received[0], 1.5F);
}

// covers: CTL-13, SES-40
TEST_F(RouterNode, AbsoluteTopicNamesAreRefused)
{
    RouterFixture fixture("abstopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    // No drain between the two declares: each expect_topic_req drains the
    // STATUS the previous declare answered, so one drain at the end sees
    // both verdicts.
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "/abs1"));
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "/abs2"));
    bool refused_pub = false;
    bool refused_sub = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u) {
        if (decoded[3] == kBattery && decoded[4] == 0x03u) {
          refused_pub = true;
        }
        if (decoded[3] == kCmdVel && decoded[4] == 0x03u) {
          refused_sub = true;
        }
      }
    }
    EXPECT_TRUE(refused_pub) << "an absolute publisher gets TOPIC_STATUS 3";
    EXPECT_TRUE(refused_sub) << "an absolute subscription gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "announce a relative name"));
    EXPECT_TRUE(logged_has(fixture.logged(), "remapping"));
}

// covers: CTL-13, SES-40
TEST_F(RouterNode, EmptyTopicNameIsRefused)
{
    RouterFixture fixture("emptytopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 1u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", ""));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an empty name gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "announce a relative name"));
}

// covers: CTL-13, SES-40
TEST_F(RouterNode, TildeTopicNameStaysAllowed)
{
    RouterFixture fixture("tildetopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "~/nv"));
    fixture.drain();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 1u);
    EXPECT_EQ(topic_map(fixture.node()).count("/robot1/tildetopic/nv"), 1u)
      << "a tilde name resolves under the node's namespace";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, RepeatedSlashTopicNameIsRefused)
{
    RouterFixture fixture("slashname", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    // The answered TOPIC leaves its STATUS next to the following REQ, so the
    // valid name's ok verdict is read here, not in the final drain.
    bool kept = false;
    for (const auto & unit : fixture.expect_topic_req(1u)) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x00u)
      {
        kept = true;
      }
    }
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "a//b"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u) {
        if (decoded[3] == kCmdVel && decoded[4] == 0x03u) {
          refused = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the valid name still gets TOPIC_STATUS 0";
    EXPECT_TRUE(refused) << "a name with an empty segment gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "an invalid name gets no route";
    EXPECT_TRUE(logged_has(fixture.logged(), "invalid")) << "the refusal names the reason";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, SubstitutionTopicNameIsRefused)
{
    RouterFixture fixture("substname", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 1u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "a{b}c"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an unexpandable name gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "invalid")) << "the refusal names the reason";
}

// covers: CTL-13, SES-51
TEST_F(RouterNode, RelativeAndAbsoluteSpellingsConflict)
{
    RouterFixture fixture("absrel", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "/robot1/x"));
    // The answered TOPIC leaves its STATUS next to the following REQ, so the
    // absolute name's refusal is read here, not in the final drain.
    bool absolute_refused = false;
    for (const auto & unit : fixture.expect_topic_req(1u)) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x03u)
      {
        absolute_refused = true;
      }
    }
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "x"));
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[4] == 0x03u)
      {
        if (decoded[3] == kCmdVel) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(absolute_refused) << "an absolute name gets TOPIC_STATUS 3";
    EXPECT_TRUE(conflict) << "the relative spelling of the same ROS name gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: CTL-13, SES-51
TEST_F(RouterNode, RemapFoldConflicts)
{
    RouterFixture fixture("remapfold", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    // The answered TOPIC leaves its STATUS next to the following REQ, so the
    // remapped name's ok verdict is read here, not in the final drain.
    bool kept = false;
    for (const auto & unit : fixture.expect_topic_req(1u)) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kBattery && decoded[4] == 0x00u)
      {
        kept = true;
      }
    }
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32",
          "power/battery"));
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u) {
        if (decoded[3] == kCmdVel && decoded[4] == 0x03u) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the remapped name still gets TOPIC_STATUS 0";
    EXPECT_TRUE(conflict) << "the name it remaps onto gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u) << "the fold gets no second route";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: CTL-13, SES-50
TEST_F(RouterNode, HandshakeWithoutNodeServicesKeepsRawNames)
{
    RouterFixture fixture("nonodesvc", remapped(), RouterParams{}, 512u, true, SessionConfig(),
      true, false);
    fixture.handshake();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 1u)
      << "without node interfaces the announced names still route";
}

// covers: CTL-13, SES-41
TEST_F(RouterNode, DenylistedTopicNameIsRefused)
{
    RouterFixture fixture("denytopic", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, float_hash.data(), "std_msgs/msg/Float32", "rosout"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kCmdVel && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "a denylisted topic gets TOPIC_STATUS 3";
    EXPECT_EQ(topic_map(fixture.node()).count("/robot1/rosout"), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "reserved"));
}

// covers: CTL-13, SES-42
TEST_F(RouterNode, AllowlistRefusesUnlistedTopics)
{
    RouterParams params;
    params.names_allow = {{"pub", "battery", "std_msgs/msg/Float32"}};
    RouterFixture fixture("allowtopic", remapped(), params);
    fixture.deliver_frame(kHelperControl, 0u, fixture.hello_two());
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist", "cmd_vel"));
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u &&
        decoded[3] == kCmdVel && decoded[4] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an unlisted topic gets TOPIC_STATUS 3";
    EXPECT_EQ(fixture.router().publisher_count(), 1u) << "a listed topic still routes";
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "names.allow"));
}

// covers: SVR-7, SES-40
TEST_F(RouterNode, AbsoluteServiceNameIsRefused)
{
    RouterFixture fixture("abssvc", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "/reset"));
    fixture.deliver_frame(kServicesTopic, 1u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an absolute service gets SVC_STATUS 3";
    const auto services = fixture.node()->get_service_names_and_types();
    EXPECT_TRUE(services.find("/robot1/reset") == services.end());
    EXPECT_TRUE(logged_has(fixture.logged(), "announce a relative name"));
    EXPECT_TRUE(logged_has(fixture.logged(), "remapping"));
}

// covers: SVR-7, SES-41
TEST_F(RouterNode, DenylistedServiceNameIsRefused)
{
    RouterFixture fixture("denysvc", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(
        0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "describe_parameters"));
    fixture.deliver_frame(kServicesTopic, 1u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "a denylisted service gets SVC_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "reserved"));
}

// covers: SVR-7, SES-42
TEST_F(RouterNode, AllowlistRefusesUnlistedServices)
{
    RouterParams params;
    params.names_allow = {{"srv", "reset", "std_srvs/srv/Trigger"},
      {"cli", "trigger", "std_srvs/srv/Trigger"}};
    RouterFixture fixture("allowsvc", remapped(), params);
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "reset"));
    const std::array<std::uint8_t, 8> cam_hash =
      installed_service_hash("sensor_msgs/srv/SetCameraInfo");
    fixture.deliver_frame(kServicesTopic, 1u,
      helper_service_declare(
        1u, 0x01u, cam_hash.data(), "sensor_msgs/srv/SetCameraInfo", "trigger"));
    fixture.deliver_frame(kServicesTopic, 2u,
      helper_service_declare(2u, 0x01u, hash.data(), "std_srvs/srv/Trigger", "call"));
    fixture.deliver_frame(kServicesTopic, 3u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x03u, 0x01u});
    bool refused_type = false;
    bool refused_name = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus && decoded[5] == 0x03u)
      {
        if (decoded[4] == 0x01u) {
          refused_type = true;
        }
        if (decoded[4] == 0x02u) {
          refused_name = true;
        }
      }
    }
    EXPECT_TRUE(refused_type) << "a type outside names.allow gets SVC_STATUS 3";
    EXPECT_TRUE(refused_name) << "a name outside names.allow gets SVC_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "names.allow"));
    auto reset = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
    EXPECT_TRUE(reset->wait_for_service(std::chrono::seconds(10)))
      << "a listed service still routes";
}

// covers: SVR-7, SES-49
TEST_F(RouterNode, NulServiceNameIsRefused)
{
    RouterFixture fixture("nulsvc", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    std::string name = "reset";
    name[2] = '\0';
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", name));
    fixture.deliver_frame(kServicesTopic, 1u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "a service name with NUL gets SVC_STATUS 3";
    const auto services = fixture.node()->get_service_names_and_types();
    EXPECT_TRUE(services.find("/robot1/reset") == services.end());
    EXPECT_TRUE(logged_has(fixture.logged(), "NUL")) << "the refusal names the reason";
}

// covers: SVR-7, SES-50
TEST_F(RouterNode, InvalidServiceNameIsRefused)
{
    RouterFixture fixture("badsvc", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "a//b"));
    fixture.deliver_frame(kServicesTopic, 1u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an invalid service name gets SVC_STATUS 3";
    const auto services = fixture.node()->get_service_names_and_types();
    EXPECT_TRUE(services.find("/robot1/a//b") == services.end());
    EXPECT_TRUE(logged_has(fixture.logged(), "invalid")) << "the refusal names the reason";
}

// covers: SVR-7, SES-49
TEST_F(RouterNode, NulServiceTypeIsRefused)
{
    RouterFixture fixture("nulsrvtype", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    std::string type = "std_srvs/srv/Trigger";
    type[10] = '\0';
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), type, "reset"));
    fixture.deliver_frame(kServicesTopic, 1u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "a service type with NUL gets SVC_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "NUL")) << "the refusal names the reason";
}

// covers: SVR-7, SES-51
TEST_F(RouterNode, ServiceClientServerSameNameConflicts)
{
    RouterFixture fixture("svcdup", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "dup"));
    fixture.deliver_frame(kServicesTopic, 1u,
      helper_service_declare(1u, 0x01u, hash.data(), "std_srvs/srv/Trigger", "dup"));
    fixture.deliver_frame(kServicesTopic, 2u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x02u, 0x01u});
    bool kept = false;
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus)
      {
        if (decoded[4] == 0x00u && decoded[5] == 0x00u) {
          kept = true;
        }
        if (decoded[4] == 0x01u && decoded[5] == 0x03u) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the first direction still gets SVC_STATUS 0";
    EXPECT_TRUE(conflict) << "the same service name in the other direction gets SVC_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: SVR-7, SES-51
TEST_F(RouterNode, ServiceRemapFoldConflicts)
{
    RouterFixture fixture("svcfold", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.deliver_frame(kServicesTopic, 0u,
      helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "battery"));
    fixture.deliver_frame(kServicesTopic, 1u,
      helper_service_declare(1u, 0x01u, hash.data(), "std_srvs/srv/Trigger", "power/battery"));
    fixture.deliver_frame(kServicesTopic, 2u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x02u, 0x01u});
    bool kept = false;
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus)
      {
        if (decoded[4] == 0x00u && decoded[5] == 0x00u) {
          kept = true;
        }
        if (decoded[4] == 0x01u && decoded[5] == 0x03u) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the remapped name still gets SVC_STATUS 0";
    EXPECT_TRUE(conflict) << "the name it remaps onto gets SVC_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: ACT-7, SES-40
TEST_F(RouterNode, AbsoluteActionNameIsRefused)
{
    RouterFixture fixture("absact", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "/spin"));
    fixture.deliver_frame(kHelperActions, 1u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an absolute action gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "announce a relative name"));
    EXPECT_TRUE(logged_has(fixture.logged(), "remapping"));
    auto spin =
      rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(fixture.node(), "/spin");
    EXPECT_FALSE(spin->wait_for_action_server(std::chrono::milliseconds(200)));
}

// covers: ACT-7, SES-42
TEST_F(RouterNode, AllowlistRefusesUnlistedActions)
{
    RouterParams params;
    params.names_allow = {{"act", "spin", "tf2_msgs/action/LookupTransform"}};
    RouterFixture fixture("allowact", remapped(), params);
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
    fixture.deliver_frame(kHelperActions, 1u,
      helper_action_declare(1u, hash.data(), "tf2_msgs/action/LookupTransform", "spin2"));
    fixture.deliver_frame(kHelperActions, 2u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x02u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus && decoded[4] == 0x01u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an unlisted action gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "names.allow"));
    auto spin =
      rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(fixture.node(), "spin");
    EXPECT_TRUE(spin->wait_for_action_server(std::chrono::seconds(10)))
      << "a listed action still routes";
}

// covers: ACT-7, SES-41
TEST_F(RouterNode, DenylistedActionNameIsRefused)
{
    RouterFixture fixture("denyact", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "rosout"));
    fixture.deliver_frame(kHelperActions, 1u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "a denylisted action gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "reserved"));
}

// covers: ACT-7, SES-49
TEST_F(RouterNode, NulActionNameIsRefused)
{
    RouterFixture fixture("nulact", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    std::string name = "spin";
    name[2] = '\0';
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", name));
    fixture.deliver_frame(kHelperActions, 1u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an action name with NUL gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "NUL")) << "the refusal names the reason";
}

// covers: ACT-7, SES-50
TEST_F(RouterNode, InvalidActionNameIsRefused)
{
    RouterFixture fixture("badact", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "a//b"));
    fixture.deliver_frame(kHelperActions, 1u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an invalid action name gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "invalid")) << "the refusal names the reason";
}

// covers: ACT-7, SES-49
TEST_F(RouterNode, NulActionTypeIsRefused)
{
    RouterFixture fixture("nulacttype", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    std::string type = "tf2_msgs/action/LookupTransform";
    type[8] = '\0';
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), type, "spin"));
    fixture.deliver_frame(kHelperActions, 1u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
    bool refused = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
      {
        refused = true;
      }
    }
    EXPECT_TRUE(refused) << "an action type with NUL gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "NUL")) << "the refusal names the reason";
}

// covers: ACT-7, SES-51
TEST_F(RouterNode, DuplicateActionNameConflicts)
{
    RouterFixture fixture("actdup", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
    fixture.deliver_frame(kHelperActions, 1u,
      helper_action_declare(1u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
    fixture.deliver_frame(kHelperActions, 2u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x02u, 0x01u});
    bool kept = false;
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus)
      {
        if (decoded[4] == 0x00u && decoded[5] == 0x00u) {
          kept = true;
        }
        if (decoded[4] == 0x01u && decoded[5] == 0x03u) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the first announcement still gets ACT_STATUS 0";
    EXPECT_TRUE(conflict) << "the same action name twice gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: ACT-7, SES-51
TEST_F(RouterNode, ActionRemapFoldConflicts)
{
    RouterFixture fixture("actfold", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.deliver_frame(kHelperActions, 0u,
      helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "battery"));
    fixture.deliver_frame(kHelperActions, 1u,
      helper_action_declare(1u, hash.data(), "tf2_msgs/action/LookupTransform", "power/battery"));
    fixture.deliver_frame(kHelperActions, 2u,
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x02u, 0x01u});
    bool kept = false;
    bool conflict = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus)
      {
        if (decoded[4] == 0x00u && decoded[5] == 0x00u) {
          kept = true;
        }
        if (decoded[4] == 0x01u && decoded[5] == 0x03u) {
          conflict = true;
        }
      }
    }
    EXPECT_TRUE(kept) << "the remapped name still gets ACT_STATUS 0";
    EXPECT_TRUE(conflict) << "the name it remaps onto gets ACT_STATUS 3";
    EXPECT_TRUE(logged_has(fixture.logged(), "announced twice"))
      << "the second refusal names the conflict";
}

// covers: SES-40, SES-41, SES-42, SES-50, SES-51
TEST_F(RouterNode, EndpointGateRefusesTheSameNamesForEveryKind)
{
  // One table drives topics, services in both roles, and actions through
  // the same gate cases: the STATUS verdict and the log agree for every
  // family. The allowlist names the valid and duplicated rows, so the
  // invalid row still reaches the name validator instead of stopping at
  // the allowlist.
  struct GateCase {
    const char * name;
    std::uint8_t verdict;
    const char * log;
  };
  const GateCase cases[] = {
    {"/gate_abs", 0x03u, "announce a relative name"},
    {"rosout", 0x03u, "reserved"},
    {"a//b", 0x03u, "invalid"},
    {"gate_dup", 0x00u, ""},
    {"gate_dup", 0x03u, "announced twice"},
    {"gate_other", 0x03u, "names.allow"},
  };
  constexpr std::size_t kCases = sizeof(cases) / sizeof(cases[0]);
  {
    RouterParams params;
    params.names_allow = {
      {"pub", "gate_dup", "std_msgs/msg/Float32"},
      {"sub", "gate_dup", "std_msgs/msg/Float32"},
      {"pub", "a//b", "std_msgs/msg/Float32"},
      {"sub", "a//b", "std_msgs/msg/Float32"},
    };
    RouterFixture fixture("gatetopic", remapped(), params);
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 6u, 512u));
    fixture.advance_past_boot_wait();
    const std::array<std::uint8_t, 8> hash = installed_hash("std_msgs/msg/Float32");
    for (std::size_t i = 0u; i < kCases; ++i) {
      const std::uint8_t flags = (i % 2u == 0u) ? 0x00u : 0x01u;
      fixture.deliver_frame(kHelperControl, static_cast<std::uint8_t>(1u + i),
        helper_topic(static_cast<std::uint8_t>(i),
          static_cast<std::uint8_t>(kBattery + i), flags, hash.data(),
          "std_msgs/msg/Float32", cases[i].name));
    }
    std::map<std::uint8_t, std::uint8_t> verdicts;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 5u && decoded[0] == kHelperControl && decoded[2] == 0x05u) {
        verdicts[decoded[3]] = decoded[4];
      }
    }
    for (std::size_t i = 0u; i < kCases; ++i) {
      const std::uint8_t id = static_cast<std::uint8_t>(kBattery + i);
      ASSERT_TRUE(verdicts.count(id) != 0u) << "topic row " << i << " gets a TOPIC_STATUS";
      EXPECT_EQ(verdicts[id], cases[i].verdict)
        << "topic row " << i << " ('" << cases[i].name << "')";
    }
    for (const GateCase & gate_case : cases) {
      if (gate_case.verdict != 0u) {
        EXPECT_TRUE(logged_has(fixture.logged(), gate_case.log))
          << "topic '" << gate_case.name << "' logs '" << gate_case.log << "'";
      }
    }
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 1u) << "only the first gate_dup routes";
  }
  {
    RouterParams params;
    params.names_allow = {
      {"srv", "gate_dup", "std_srvs/srv/Trigger"},
      {"cli", "gate_dup", "std_srvs/srv/Trigger"},
      {"srv", "a//b", "std_srvs/srv/Trigger"},
      {"cli", "a//b", "std_srvs/srv/Trigger"},
    };
    RouterFixture fixture("gatesvc", remapped(), params);
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    for (std::size_t i = 0u; i < kCases; ++i) {
      const std::uint8_t role = (i % 2u == 0u) ? 0x00u : 0x01u;
      fixture.deliver_frame(kServicesTopic, static_cast<std::uint8_t>(i),
        helper_service_declare(static_cast<std::uint8_t>(i), role, hash.data(),
          "std_srvs/srv/Trigger", cases[i].name));
    }
    fixture.deliver_frame(kServicesTopic, static_cast<std::uint8_t>(kCases),
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, static_cast<std::uint8_t>(kCases), 0x01u});
    std::map<std::uint8_t, std::uint8_t> verdicts;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcStatus)
      {
        verdicts[decoded[4]] = decoded[5];
      }
    }
    for (std::size_t i = 0u; i < kCases; ++i) {
      const std::uint8_t index = static_cast<std::uint8_t>(i);
      ASSERT_TRUE(verdicts.count(index) != 0u) << "service row " << i << " gets a SVC_STATUS";
      EXPECT_EQ(verdicts[index], cases[i].verdict)
        << "service row " << i << " ('" << cases[i].name << "')";
    }
    for (const GateCase & gate_case : cases) {
      if (gate_case.verdict != 0u) {
        EXPECT_TRUE(logged_has(fixture.logged(), gate_case.log))
          << "service '" << gate_case.name << "' logs '" << gate_case.log << "'";
      }
    }
    const auto diag = fixture.router().diagnostics();
    ASSERT_EQ(diag.services.size(), kCases);
    for (std::size_t i = 0u; i < kCases; ++i) {
      EXPECT_EQ(diag.services[i].status, cases[i].verdict)
        << "service row " << i << " reports its verdict";
      EXPECT_FALSE(diag.services[i].route_missing)
        << "service row " << i << " ('" << cases[i].name << "') keeps no missing route";
    }
  }
  {
    RouterParams params;
    params.names_allow = {
      {"act", "gate_dup", "tf2_msgs/action/LookupTransform"},
      {"act", "a//b", "tf2_msgs/action/LookupTransform"},
    };
    RouterFixture fixture("gateact", remapped(), params);
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
        "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kServicesTopic, 0u,
      std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    for (std::size_t i = 0u; i < kCases; ++i) {
      fixture.deliver_frame(kHelperActions, static_cast<std::uint8_t>(i),
        helper_action_declare(static_cast<std::uint8_t>(i), hash.data(),
          "tf2_msgs/action/LookupTransform", cases[i].name));
    }
    fixture.deliver_frame(kHelperActions, static_cast<std::uint8_t>(kCases),
      std::vector<std::uint8_t>{kHelperActStatus, 0x00u, static_cast<std::uint8_t>(kCases),
        0x01u});
    std::map<std::uint8_t, std::uint8_t> verdicts;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActStatus)
      {
        verdicts[decoded[4]] = decoded[5];
      }
    }
    for (std::size_t i = 0u; i < kCases; ++i) {
      const std::uint8_t index = static_cast<std::uint8_t>(i);
      ASSERT_TRUE(verdicts.count(index) != 0u) << "action row " << i << " gets an ACT_STATUS";
      EXPECT_EQ(verdicts[index], cases[i].verdict)
        << "action row " << i << " ('" << cases[i].name << "')";
    }
    for (const GateCase & gate_case : cases) {
      if (gate_case.verdict != 0u) {
        EXPECT_TRUE(logged_has(fixture.logged(), gate_case.log))
          << "action '" << gate_case.name << "' logs '" << gate_case.log << "'";
      }
    }
    const auto diag = fixture.router().diagnostics();
    ASSERT_EQ(diag.actions.size(), kCases);
    for (std::size_t i = 0u; i < kCases; ++i) {
      EXPECT_EQ(diag.actions[i].status, cases[i].verdict)
        << "action row " << i << " reports its verdict";
      EXPECT_FALSE(diag.actions[i].route_missing)
        << "action row " << i << " ('" << cases[i].name << "') keeps no missing route";
    }
    auto spin =
      rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(fixture.node(), "gate_dup");
    EXPECT_TRUE(spin->wait_for_action_server(std::chrono::seconds(10)))
      << "the listed action still routes";
  }
}

TEST_F(RouterNode, BadBoolLoggedWithFieldPath)
{
    RouterFixture fixture("badbool", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(9u, 1u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> bool_hash = installed_hash("std_msgs/msg/Bool");
    fixture.deliver_frame(kHelperControl, 1u,
                          helper_topic(0u, kBattery, 0x00u, bool_hash.data(), "std_msgs/msg/Bool",
          "flag"));
    fixture.drain();
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    std::vector<bool> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Bool>(
        "flag", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Bool & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(kBattery, 0u, {0x02});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a bad bool byte is dropped, never published";
    EXPECT_TRUE(logged_has(fixture.logged(), "flag")) << "the drop names the topic";
    EXPECT_TRUE(logged_has(fixture.logged(), "data")) << "the drop names the field path";
}

TEST_F(RouterNode, FramesOutsideARouteAreIgnored)
{
    RouterFixture fixture("stray", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(20u, 0u, {0x00, 0x00, 0xC0, 0x3F});
    fixture.deliver_frame(kCmdVel, 0u, {0x01});
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "no route means no publication";
}

TEST_F(RouterNode, KeepLatestSubDropsTheOlderMessage)
{
    RouterFixture fixture("latest", remapped(), RouterParams{});
    fixture.handshake(0x05u);
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist first;
    first.linear.x = 1.0;
    pub->publish(first);
    spin_node(fixture.node());
    geometry_msgs::msg::Twist second;
    second.linear.x = 2.0;
    pub->publish(second);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(fixture.router().dropped(kCmdVel), 1u) << "the replaced message is counted";
    const std::vector<std::uint8_t> decoded = fixture.expect_one_frame();
    ASSERT_GE(decoded.size(), 12u);
    const std::vector<std::uint8_t> want{0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40};
    EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 2u, decoded.begin() + 10u), want)
        << "only the newest message goes out";
}

TEST_F(RouterNode, OversizeRosMessageIsDropped)
{
    RouterFixture fixture("big", remapped(), RouterParams{}, 20u);
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist twist;
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(fixture.drain().empty()) << "a frame past max_frame never goes out";
    EXPECT_TRUE(logged_has(fixture.logged(), "cmd_vel")) << "the drop names the topic";
    EXPECT_EQ(fixture.router().dropped(kCmdVel), 0u) << "the pacer never saw it";
}

TEST_F(RouterNode, IdenticalRehandshakeKeepsRoutes)
{
    RouterFixture fixture("re", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "power/battery", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.handshake(0x01u, 8u);
    EXPECT_EQ(fixture.router().publisher_count(), 1u);
    EXPECT_EQ(fixture.router().subscription_count(), 1u);
    fixture.deliver_frame(kBattery, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u) << "traffic flows again after the re-handshake";
    EXPECT_FLOAT_EQ(received[0], 1.5F);
}

TEST_F(RouterNode, AlternatingTablesBoundEndpointCreations)
{
    SessionConfig storm;
    storm.max_resets_per_minute = 100000;
    RouterFixture fixture("alternating", remapped(), RouterParams{}, 512u, true, storm);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    const auto handshake_table = [&](bool second) {
        const std::string tag = second ? "b" : "a";
        fixture.deliver_frame(kHelperControl, 0u, helper_hello(0u, 2u));
        fixture.advance_past_boot_wait();
        fixture.expect_topic_req(0u);
        fixture.deliver_frame(
          kHelperControl, 1u,
          helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32",
            "battery_" + tag));
        fixture.expect_topic_req(1u);
        fixture.deliver_frame(
          kHelperControl, 2u,
          helper_topic(1u, kCmdVel, 0x01u, twist_hash.data(), "geometry_msgs/msg/Twist",
            "cmd_vel_" + tag));
        fixture.drain();
      };
    handshake_table(false);
    EXPECT_EQ(fixture.router().diagnostics().endpoint_creations, 2u)
        << "the first handshake is exempt from the budget";
    for (int i = 0; i < 40; ++i) {
      handshake_table(i % 2 == 0);
    }
    const Router::Diagnostics bounded = fixture.router().diagnostics();
    EXPECT_LE(bounded.endpoint_creations, 62u)
        << "forty alternating re-handshakes stay within the per-minute budget";
    EXPECT_TRUE(
      std::any_of(bounded.topics.begin(), bounded.topics.end(),
        [](const Router::TopicDiagnostics & topic) {return topic.route_missing;}))
        << "the excess topics wait without a route";
    fixture.advance(61000u);
    handshake_table(false);
    const Router::Diagnostics healed = fixture.router().diagnostics();
    EXPECT_FALSE(
      std::any_of(healed.topics.begin(), healed.topics.end(),
        [](const Router::TopicDiagnostics & topic) {return topic.route_missing;}))
        << "the budget refills and the missing routes heal";
}

TEST_F(RouterNode, AlternatingServiceTablesBoundEndpointCreations)
{
    SessionConfig storm;
    storm.max_resets_per_minute = 100000;
    RouterFixture fixture("alternating_svc", remapped(), RouterParams{}, 512u, true, storm);
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    const auto handshake_table = [&](bool second) {
        const std::string tag = second ? "b" : "a";
        fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
        fixture.advance_past_boot_wait();
        fixture.deliver_frame(kHelperControl, 1u,
          helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
            "std_msgs/msg/Float32", "battery"));
        fixture.deliver_frame(
          kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
        fixture.deliver_frame(kServicesTopic, 0u,
          helper_service_declare(
            0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "reset_" + tag));
        fixture.deliver_frame(kServicesTopic, 1u,
          helper_service_declare(
            1u, 0x01u, hash.data(), "std_srvs/srv/Trigger", "trigger_" + tag));
        fixture.deliver_frame(kServicesTopic, 2u,
          std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x02u, 0x01u});
        fixture.drain();
      };
    handshake_table(false);
    EXPECT_EQ(fixture.router().diagnostics().endpoint_creations, 3u)
        << "the first handshake is exempt from the budget";
    for (int i = 0; i < 40; ++i) {
      handshake_table(i % 2 == 0);
    }
    const Router::Diagnostics bounded = fixture.router().diagnostics();
    EXPECT_LE(bounded.endpoint_creations, 63u)
        << "forty alternating re-handshakes stay within the per-minute budget";
    fixture.advance(61000u);
    handshake_table(false);
    EXPECT_GT(fixture.router().diagnostics().endpoint_creations, bounded.endpoint_creations)
        << "the budget refills and the missing services heal";
}

TEST_F(RouterNode, AlternatingActionTablesBoundEndpointCreations)
{
    SessionConfig storm;
    storm.max_resets_per_minute = 100000;
    RouterFixture fixture("alternating_act", remapped(), RouterParams{}, 512u, true, storm);
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    const auto handshake_table = [&](bool second) {
        const std::string tag = second ? "b" : "a";
        fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
        fixture.advance_past_boot_wait();
        fixture.deliver_frame(kHelperControl, 1u,
          helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
            "std_msgs/msg/Float32", "battery"));
        fixture.deliver_frame(
          kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
        fixture.deliver_frame(kServicesTopic, 0u,
          std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
        fixture.deliver_frame(kHelperActions, 0u,
          helper_action_declare(
            0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin_" + tag));
        fixture.deliver_frame(kHelperActions, 1u,
          helper_action_declare(1u, hash.data(), "tf2_msgs/action/LookupTransform",
            "spin2_" + tag));
        fixture.deliver_frame(kHelperActions, 2u,
          std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x02u, 0x01u});
        fixture.drain();
      };
    handshake_table(false);
    EXPECT_EQ(fixture.router().diagnostics().endpoint_creations, 3u)
        << "the first handshake is exempt from the budget";
    for (int i = 0; i < 40; ++i) {
      handshake_table(i % 2 == 0);
    }
    const Router::Diagnostics bounded = fixture.router().diagnostics();
    EXPECT_LE(bounded.endpoint_creations, 63u)
        << "forty alternating re-handshakes stay within the per-minute budget";
    fixture.advance(61000u);
    handshake_table(false);
    EXPECT_GT(fixture.router().diagnostics().endpoint_creations, bounded.endpoint_creations)
        << "the budget refills and the missing actions heal";
}

TEST_F(RouterNode, RateOverrideKeysOnTheAnnouncedName)
{
    RouterParams params;
    params.rate_limits["cmd_vel"] = 1.0;
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "cmd_vel:=steer/cmd_vel"});
    RouterFixture fixture("remaprate", options, params);
    fixture.handshake();
    EXPECT_EQ(topic_map(fixture.node()).count("/robot1/steer/cmd_vel"), 1u)
        << "the launch remapping renames the subscription";
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist twist;
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(fixture.drain().size(), 1u) << "the first frame goes out at once";
    pub->publish(twist);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(fixture.drain().empty()) << "the announced-name override paces the remapped topic";
    fixture.advance(1000u);
    const std::vector<std::vector<std::uint8_t>> last = fixture.drain();
    ASSERT_EQ(last.size(), 2u) << "the heartbeat and the paced frame";
    const std::vector<std::uint8_t> heartbeat = fixture.checked_decode(last[0]);
    ASSERT_GE(heartbeat.size(), 1u);
    EXPECT_EQ(heartbeat[0], 4u) << "the heartbeat goes out on its period";
    const std::vector<std::uint8_t> paced = fixture.checked_decode(last[1]);
    ASSERT_GE(paced.size(), 4u);
    EXPECT_EQ(paced[0], kCmdVel) << "the second frame follows its second";
}

TEST_F(RouterNode, RehandshakeRefreshesTheBurst)
{
    RouterParams params;
    params.tx_budget_pct = 10;
    RouterFixture fixture("burst", remapped(), params);
    fixture.handshake(0x01u, 7u, true, 0x01u, 512u);
    auto pub = fixture.node()->create_publisher<std_msgs::msg::String>("log_text", 10);
    std_msgs::msg::String text;
    text.data = std::string(1500, 'z');
    const auto log_frames = [&fixture]() {
      std::size_t count = 0;
      for (const auto & unit : fixture.drain()) {
        const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
        if (!decoded.empty() && decoded[0] == RouterFixture::kLogText) {
          ++count;
        }
      }
      return count;
    };
    pub->publish(text);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(log_frames(), 0u) << "a 1506 byte frame never fits a 512 byte max_frame";
    fixture.handshake(0x01u, 8u, true, 0x01u, 2048u);
    EXPECT_EQ(fixture.router().subscription_count(), 2u) << "the identical table keeps its routes";
    pub->publish(text);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_EQ(log_frames(), 0u) << "the 1152 byte budget cannot carry 1513 bytes yet";
    fixture.advance(1000u);
    EXPECT_EQ(log_frames(), 1u) << "the refreshed burst carries the frame";
}

TEST_F(RouterNode, MissingRouteIsRetriedOnLaterPolls)
{
    RouterFixture fixture("repair", remapped(), RouterParams{});
  // The first handshake is exempt from the creation budget, so the
  // back-to-back second table leaves its last topic without a route.
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 61);
    EXPECT_EQ(fixture.router().publisher_count(), 60u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
  // Later polls retry the missing route instead of losing it silently: it
  // waits while the budget is spent, then the refilled budget serves it.
    const auto count_named = [&fixture]() {
      return std::count_if(fixture.logged().begin(), fixture.logged().end(),
      [](const std::string & line) {
            return line.find("'fill60'") != std::string::npos;
          });
    };
    EXPECT_EQ(count_named(), 0u) << "the missing route has no endpoint yet";
    fixture.advance(999u);
    EXPECT_EQ(fixture.router().publisher_count(), 60u) << "the spent budget waits";
    fixture.advance(1000u);
    EXPECT_EQ(fixture.router().publisher_count(), 61u) << "the refilled budget heals the route";
    EXPECT_GE(count_named(), 1u) << "the repair serves the missing route";
    std::vector<float> received;
    auto sub = fixture.node()->create_subscription<std_msgs::msg::Float32>(
        "fill0", rclcpp::QoS(10).best_effort(),
    [&received](const std_msgs::msg::Float32 & msg) {received.push_back(msg.data);});
    fixture.deliver_frame(16u, 0u, {0x00, 0x00, 0xC0, 0x3F});
    spin_node(fixture.node());
    ASSERT_EQ(received.size(), 1u) << "the healthy route keeps flowing";
}

TEST_F(RouterNode, TwoMissingRoutesAreRetried)
{
    RouterFixture fixture("repairtwo", remapped(), RouterParams{});
  // The back-to-back second table holds two topics past the budget, so
  // both wait without a route and both heal as the budget refills.
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 62);
    EXPECT_EQ(fixture.router().publisher_count(), 60u);
    const auto count_named = [&fixture](const std::string & name) {
      return std::count_if(
            fixture.logged().begin(), fixture.logged().end(),
        [&name](const std::string & line) {
          return line.find("'" + name + "'") != std::string::npos;
            });
    };
    EXPECT_EQ(count_named("fill60"), 0u) << "the first missing route has no endpoint yet";
    EXPECT_EQ(count_named("fill61"), 0u) << "the second missing route has no endpoint yet";
    fixture.advance(1500u);
    EXPECT_GE(count_named("fill60"), 1u) << "the first missing route is retried";
    EXPECT_EQ(count_named("fill61"), 0u) << "one refill serves one route";
    // The refill spans the link timeout, so a user frame keeps the session
    // connected while the second refill accrues.
    fixture.deliver_frame(16u, 0u, {0x00, 0x00, 0xC0, 0x3F});
    fixture.advance(1000u);
    EXPECT_GE(count_named("fill61"), 1u) << "the next refill serves the second route";
    EXPECT_EQ(fixture.router().publisher_count(), 62u) << "both missing routes heal";
}

TEST_F(RouterNode, MissingRouteSurfacesInDiagnostics)
{
    RouterFixture fixture("diagmissing", remapped(), RouterParams{});
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 61);
    const Router::Diagnostics diagnostics = fixture.router().diagnostics();
    ASSERT_EQ(diagnostics.topics.size(), 61u);
    std::size_t missing = 0u;
    for (const auto & topic : diagnostics.topics) {
      if (topic.route_missing) {
        ++missing;
        EXPECT_FALSE(topic.route_error.empty()) << "the missing route names its reason";
      }
    }
    EXPECT_EQ(missing, 1u) << "the budgeted route reports missing";
}

// covers: PAR-9
TEST_F(RouterNode, McuParametersBecomeRosParameters)
{
    RouterFixture fixture("params", remapped(), RouterParams{});
    fixture.handshake_with_params();
    ASSERT_TRUE(fixture.node()->has_parameter("led")) << "the MCU bool is a ROS parameter";
    EXPECT_EQ(fixture.node()->get_parameter("led").as_bool(), true);
    ASSERT_TRUE(fixture.node()->has_parameter("rate")) << "the MCU i64 is a ROS parameter";
    EXPECT_EQ(fixture.node()->get_parameter("rate").as_int(), 2);
}

// covers: PAR-1, PAR-8
TEST_F(RouterNode, RosParameterSetSendsASetToTheMcu)
{
    RouterFixture fixture("paramset", remapped(), RouterParams{});
    fixture.handshake_with_params();
    const auto result =
    fixture.node()->set_parameters({rclcpp::Parameter("led", false), rclcpp::Parameter("rate", 5)});
    ASSERT_EQ(result.size(), 2u);
    EXPECT_TRUE(result[0].successful) << result[0].reason;
    EXPECT_TRUE(result[1].successful) << result[1].reason;
  // The first SET goes out at once; the second waits behind it for its
  // ack, as the reliable channel allows one outstanding frame ([REL-2]).
    std::uint8_t led_rel = 0u;
    bool saw_led = false;
    for (const auto & unit : fixture.drain()) {
    const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u &&
      decoded[4] == 0x00u)
    {
      EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 5, decoded.end() - 2),
                      std::vector<std::uint8_t>{0x00u});
      led_rel = decoded[3];
      saw_led = true;
    }
    }
    EXPECT_TRUE(saw_led) << "the bool set reaches the wire as one byte";
    fixture.deliver_frame(kAckTopic, 0u, {kParamsTopic, led_rel});
    fixture.advance(1u);
    bool saw_rate = false;
    for (const auto & unit : fixture.drain()) {
    const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u &&
      decoded[4] == 0x01u)
    {
      EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 5, decoded.end() - 2),
                      std::vector<std::uint8_t>({0x05u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
          0x00u}));
      saw_rate = true;
    }
    }
    EXPECT_TRUE(saw_rate) << "the i64 set reaches the wire as eight bytes";
}

// covers: PAR-1, PAR-8
TEST_F(RouterNode, LongStringSetUsesMultiByteVarint)
{
  // A 200 byte string needs a two byte length prefix ([ENC-7]): the SET
  // carries the continuation bit the short defaults never exercise.
    RouterFixture fixture("longstring", remapped(), RouterParams{});
    fixture.handshake_with_params();
    const std::string text(200u, 'x');
    const auto result = fixture.node()->set_parameters({rclcpp::Parameter("label", text)});
    ASSERT_EQ(result.size(), 1u);
    EXPECT_TRUE(result[0].successful) << result[0].reason;
    const auto sets = fixture.param_sets();
    ASSERT_EQ(sets.count(3u), 1u);
    std::vector<std::uint8_t> want{0xC8u, 0x01u};
    want.insert(want.end(), text.begin(), text.end());
    EXPECT_EQ(sets.at(3u).value, want);
}

// covers: PAR-1, PAR-3
TEST_F(RouterNode, LongDefaultDecodesMultibyteVarint)
{
  // A 200 byte default exercises the two byte length prefix on the
  // declare path, where the short defaults never loop ([ENC-7]).
    RouterFixture fixture("longdefault", remapped(), RouterParams{});
    const auto writes = fixture.handshake_with_params(7u, true, false, true);
    ASSERT_TRUE(fixture.node()->has_parameter("label"));
    EXPECT_EQ(fixture.node()->get_parameter("label").as_string(), std::string(200u, 'x'));
    for (const auto & unit : writes) {
    const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
    EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u)
            << "the matching default pushes nothing";
    }
}

// covers: PAR-9
TEST_F(RouterNode, LaunchOverrideIsPushedAfterTheHandshake)
{
  // A launch file sets the MCU value before the handshake: the layer
  // declares the parameter with that value and pushes it, since it
  // differs from the announced default.
    rclcpp::NodeOptions over;
    over.arguments({"--ros-args", "-r", "battery:=power/battery", "-p", "led:=false"});
    RouterFixture fixture("override", over, RouterParams{});
    bool pushed = false;
    for (const auto & unit : fixture.handshake_with_params()) {
    const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u &&
      decoded[4] == 0x00u)
    {
      EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 5, decoded.end() - 2),
                      std::vector<std::uint8_t>{0x00u});
      pushed = true;
    }
    }
    ASSERT_TRUE(fixture.node()->has_parameter("led"));
    EXPECT_EQ(fixture.node()->get_parameter("led").as_bool(), false);
    EXPECT_TRUE(pushed) << "the overridden value goes out with SET after READY";
}

// covers: PAR-1, PAR-3, PAR-5
TEST_F(RouterNode, McuParameterCodecsCoverAllTypes)
{
    RouterFixture fixture("codecs", remapped(), RouterParams{});
    fixture.handshake_with_params();
    ASSERT_TRUE(fixture.node()->has_parameter("gain"));
    EXPECT_DOUBLE_EQ(fixture.node()->get_parameter("gain").as_double(), 1.5);
    ASSERT_TRUE(fixture.node()->has_parameter("label"));
    EXPECT_EQ(fixture.node()->get_parameter("label").as_string(), "hi");
    ASSERT_TRUE(fixture.node()->has_parameter("ro"));
    EXPECT_EQ(fixture.node()->get_parameter("ro").as_int(), 7);
    const auto result = fixture.node()->set_parameters(
    {rclcpp::Parameter("gain", 2.5), rclcpp::Parameter("label", std::string("yo"))});
    ASSERT_EQ(result.size(), 2u);
    EXPECT_TRUE(result[0].successful) << result[0].reason;
    EXPECT_TRUE(result[1].successful) << result[1].reason;
    const auto first = fixture.param_sets();
    ASSERT_EQ(first.count(2u), 1u);
    EXPECT_EQ(first.at(2u).value,
              std::vector<std::uint8_t>({0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x04u, 0x40u}));
    fixture.deliver_frame(kAckTopic, 0u, {kParamsTopic, first.at(2u).rel});
    fixture.advance(1u);
    const auto second = fixture.param_sets();
    ASSERT_EQ(second.count(3u), 1u);
    EXPECT_EQ(second.at(3u).value, std::vector<std::uint8_t>({0x02u, 'y', 'o'}));
    const auto refused = fixture.node()->set_parameters({rclcpp::Parameter("ro", 8)});
    ASSERT_EQ(refused.size(), 1u);
    EXPECT_FALSE(refused[0].successful);
    EXPECT_NE(refused[0].reason.find("read-only"), std::string::npos);
    fixture.deliver_frame(kAckTopic, 1u, {kParamsTopic, second.at(3u).rel});
    fixture.advance(1u);
    const auto cleared = fixture.node()->set_parameters({rclcpp::Parameter("label",
            std::string(""))});
    ASSERT_EQ(cleared.size(), 1u);
    ASSERT_TRUE(cleared[0].successful) << cleared[0].reason;
    const auto third = fixture.param_sets();
    ASSERT_EQ(third.count(3u), 1u);
    EXPECT_EQ(third.at(3u).value,
          std::vector<std::uint8_t>{0x00u}) << "an empty string is one zero byte";
}

// covers: PAR-1, PAR-3, ENC-12
TEST_F(RouterNode, Float64ParameterStaysBinary64On32BitDoubleMcus)
{
  // Bit 4 announces a 32-bit-double MCU, whose topics and services travel
  // narrow; a parameter still travels as binary64 ([PAR-3]), widened by
  // the MCU from the binary32 it holds.
    RouterFixture fixture("paramnarrow", remapped(), RouterParams{});
    fixture.handshake_with_params(7u, true, false, false, true);
    ASSERT_TRUE(fixture.node()->has_parameter("gain")) << "the f64 is a ROS parameter";
    EXPECT_DOUBLE_EQ(fixture.node()->get_parameter("gain").as_double(), 1.5);
    const auto result = fixture.node()->set_parameters({rclcpp::Parameter("gain", 2.5)});
    ASSERT_EQ(result.size(), 1u);
    EXPECT_TRUE(result[0].successful) << result[0].reason;
    const auto sets = fixture.param_sets();
    ASSERT_EQ(sets.count(2u), 1u);
    EXPECT_EQ(sets.at(2u).value,
              std::vector<std::uint8_t>(
      {0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x04u, 0x40u}))
        << "the f64 set travels as binary64 on a 32-bit-double link";
    fixture.deliver_frame(kAckTopic, 0u, {kParamsTopic, sets.at(2u).rel});
    fixture.advance(1u);
    const auto large = fixture.node()->set_parameters({rclcpp::Parameter("gain", 1e300)});
    ASSERT_EQ(large.size(), 1u);
    EXPECT_TRUE(large[0].successful) << large[0].reason;
    const auto large_sets = fixture.param_sets();
    ASSERT_EQ(large_sets.count(2u), 1u);
    ASSERT_EQ(large_sets.at(2u).value.size(), 8u)
        << "a large f64 travels whole as binary64, never narrowed here";
    double large_value = 0;
    std::memcpy(&large_value, large_sets.at(2u).value.data(), sizeof(large_value));
    EXPECT_DOUBLE_EQ(large_value, 1e300);
}

// covers: PAR-9
TEST_F(RouterNode, RetiredParametersArePruned)
{
  // A re-handshake without a name undeclares its ROS parameter when the
  // name is not read-only; the read-only straggler stays and its sets
  // fail until the MCU announces it again.
    const auto warnings = [](const RouterFixture & fixture) {
      int found = 0;
      for (const auto & line : fixture.logged()) {
        if (line.find("no longer announced") != std::string::npos) {
          ++found;
        }
      }
      return found;
    };
    RouterFixture fixture("drop", remapped(), RouterParams{});
    fixture.handshake_with_params();
    ASSERT_TRUE(fixture.node()->has_parameter("rate"));
    fixture.handshake_with_params(8u, false);
    EXPECT_TRUE(fixture.node()->has_parameter("led"));
    EXPECT_FALSE(fixture.node()->has_parameter("rate")) << "stale names are undeclared";
    EXPECT_FALSE(fixture.node()->has_parameter("gain"));
    EXPECT_FALSE(fixture.node()->has_parameter("label"));
    EXPECT_TRUE(fixture.node()->has_parameter("ro")) << "stale read-only names stay";
    const int retired = warnings(fixture);
    EXPECT_EQ(retired, 4) << "rate, gain, label and ro retire together";
    fixture.handshake_with_params(9u, false);
    EXPECT_EQ(warnings(fixture), retired) << "an already retired table warns once";
    const auto read_only = fixture.node()->set_parameters({rclcpp::Parameter("ro", 9)});
    ASSERT_EQ(read_only.size(), 1u);
    EXPECT_FALSE(read_only[0].successful);
    EXPECT_THROW(fixture.node()->set_parameters({rclcpp::Parameter("rate", 3)}),
                   rclcpp::exceptions::ParameterNotDeclaredException)
      << "an undeclared name never reaches the MCU";
    const auto live = fixture.node()->set_parameters({rclcpp::Parameter("led", false)});
    ASSERT_EQ(live.size(), 1u);
    EXPECT_TRUE(live[0].successful) << live[0].reason;
}

// covers: PAR-9
TEST_F(RouterNode, ExternallyUndeclaredParameterHealsAndPrunes)
{
  // A user undeclare leaves the tracking behind: the next full handshake
  // re-declares the name without consuming a lifetime slot, and a walk
  // that drops the missing name prunes the tracking without a warning.
    RouterFixture fixture("heal", remapped(), RouterParams{});
    fixture.handshake_with_params();
    ASSERT_TRUE(fixture.node()->has_parameter("rate"));
    fixture.node()->undeclare_parameter("rate");
    fixture.handshake_with_params(8u, true);
    EXPECT_TRUE(fixture.node()->has_parameter("rate")) << "the walk re-declares a missing name";
    EXPECT_EQ(fixture.router().diagnostics().mcu_params_lifetime, 5u)
      << "a returning name holds no new slot";
    const auto live = fixture.node()->set_parameters({rclcpp::Parameter("rate", 4)});
    ASSERT_EQ(live.size(), 1u);
    EXPECT_TRUE(live[0].successful) << live[0].reason;
    fixture.node()->undeclare_parameter("rate");
    fixture.handshake_with_params(9u, false);
    EXPECT_FALSE(fixture.node()->has_parameter("rate"));
    EXPECT_EQ(fixture.router().diagnostics().mcu_params, 2u)
      << "led and the stale read-only ro stay tracked";
    for (const auto & line : fixture.logged()) {
      EXPECT_EQ(line.find("not pruned"), std::string::npos) << line;
    }
}

// covers: PAR-9
TEST_F(RouterNode, WrongTypedSetFailsBeforeTheEncode)
{
  // The declaration is dynamically typed so stale names can be undeclared,
  // which lets a wrong-typed set past the middleware: the hook refuses it
  // instead of reading the wrong variant.
    RouterFixture fixture("mistyped", remapped(), RouterParams{});
    fixture.handshake_with_params();
    const auto result = fixture.node()->set_parameters({rclcpp::Parameter("led", 5)});
    ASSERT_EQ(result.size(), 1u);
    EXPECT_FALSE(result[0].successful);
    EXPECT_NE(result[0].reason.find("type mismatch"), std::string::npos);
    EXPECT_TRUE(fixture.param_sets().empty()) << "no SET goes out for a mistyped value";
}

// covers: PAR-9
TEST_F(RouterNode, McuParameterLifetimeIsCapped)
{
  // Ten handshakes of 100 new names each: the lifetime total stops at
  // the cap, the refusal is logged once, and names past the cap never
  // reach the node while stale ones are pruned.
    RouterFixture fixture("mcucap", remapped(), RouterParams{});
    for (std::uint32_t round = 0u; round < 10u; ++round) {
      fixture.handshake_with_named_params(
        7u + round, "p" + std::to_string(round) + "_", 100u);
      fixture.advance(1000u);
    }
    const Router::Diagnostics diagnostics = fixture.router().diagnostics();
    EXPECT_EQ(diagnostics.max_mcu_params, 255u);
    EXPECT_EQ(diagnostics.mcu_params_lifetime, 255u);
    EXPECT_TRUE(diagnostics.mcu_params_capped);
    EXPECT_EQ(diagnostics.mcu_params, 0u) << "every name is stale or refused by the end";
    int capped = 0;
    for (const auto & line : fixture.logged()) {
      if (line.find("lifetime cap") != std::string::npos) {
        ++capped;
      }
    }
    EXPECT_EQ(capped, 1) << "the cap refusal is logged once";
    EXPECT_FALSE(fixture.node()->has_parameter("p0_0")) << "stale names are pruned";
    EXPECT_FALSE(fixture.node()->has_parameter("p9_99")) << "names past the cap are refused";
}

// covers: PAR-8
TEST_F(RouterNode, SetsFailWhileDisconnected)
{
    RouterFixture fixture("down", remapped(), RouterParams{});
    fixture.handshake_with_params();
    fixture.advance(3000u);
    const auto result = fixture.node()->set_parameters({rclcpp::Parameter("led", false)});
    ASSERT_EQ(result.size(), 1u);
    EXPECT_FALSE(result[0].successful);
    EXPECT_NE(result[0].reason.find("link is down"), std::string::npos);
}

// covers: PAR-5
TEST_F(RouterNode, RefusedSetIsLogged)
{
    RouterFixture fixture("refused", remapped(), RouterParams{});
    fixture.handshake_with_params();
    const auto applied = fixture.node()->set_parameters({rclcpp::Parameter("led", false)});
    ASSERT_EQ(applied.size(), 1u);
    ASSERT_TRUE(applied[0].successful) << applied[0].reason;
    const auto first = fixture.param_sets();
    ASSERT_EQ(first.count(0u), 1u);
    fixture.deliver_frame(kParamsTopic, 0u, {0x04u, first.at(0u).rel, 0x00u, 0x00u});
    EXPECT_FALSE(logged_has(fixture.logged(), "refused")) << "an applied SET stays quiet";
    fixture.deliver_frame(kAckTopic, 0u, {kParamsTopic, first.at(0u).rel});
    fixture.advance(1u);
    const auto refused = fixture.node()->set_parameters({rclcpp::Parameter("led", true)});
    ASSERT_EQ(refused.size(), 1u);
    ASSERT_TRUE(refused[0].successful) << refused[0].reason;
    const auto second = fixture.param_sets();
    ASSERT_EQ(second.count(0u), 1u);
    fixture.deliver_frame(kParamsTopic, 1u, {0x04u, second.at(0u).rel, 0x00u, 0x02u});
    EXPECT_TRUE(logged_has(fixture.logged(), "refused")) << "the MCU verdict is logged";
}

// covers: PAR-5
TEST_F(RouterNode, RefusedStatusNamesEachReason)
{
  // Every refusal code the session passes on names its reason: one
  // STATUS per parameter, each acked in turn by the reliable layer.
    RouterFixture fixture("reasons", remapped(), RouterParams{});
    fixture.handshake_with_params();
    fixture.deliver_frame(kParamsTopic, 0u, {0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(kParamsTopic, 1u, {0x04u, 0x01u, 0x01u, 0x03u});
    fixture.deliver_frame(kParamsTopic, 2u, {0x04u, 0x02u, 0x02u, 0x04u});
    fixture.deliver_frame(kParamsTopic, 3u, {0x04u, 0x03u, 0x09u, 0x02u});
    EXPECT_TRUE(logged_has(fixture.logged(),
          "parameter #9: the MCU refused the set (bad type or length)"));
    EXPECT_TRUE(logged_has(fixture.logged(),
          "parameter 'led': the MCU refused the set (unknown index)"));
    EXPECT_TRUE(logged_has(fixture.logged(),
          "parameter 'rate': the MCU refused the set (read-only)"));
    EXPECT_TRUE(logged_has(fixture.logged(),
          "parameter 'gain': the MCU refused the set (out of range)"));
}

// covers: PAR-9
TEST_F(RouterNode, NoParametersInterfaceSkipsTheLayer)
{
  // The constructor default keeps the layer off: the walk still
  // completes, but nothing is declared.
    RouterFixture fixture("noparams", remapped(), RouterParams{}, 512u, true, SessionConfig{},
    false);
    fixture.handshake_with_params();
    EXPECT_FALSE(fixture.node()->has_parameter("led"));
}

// covers: PAR-9
TEST_F(RouterNode, MismatchedOverrideIsNotDeclared)
{
  // A launch value of the wrong type cannot become the parameter: the
  // declare refuses it, while the walk still completes.
    rclcpp::NodeOptions over;
    over.arguments({"--ros-args", "-p", "led:=oops"});
    RouterFixture fixture("mistype", over, RouterParams{});
    fixture.handshake_with_params();
    EXPECT_FALSE(fixture.node()->has_parameter("led"));
    EXPECT_TRUE(logged_has(fixture.logged(), "not declared"));
    EXPECT_TRUE(fixture.node()->has_parameter("rate")) << "the table around the gap still declares";
}

// covers: PAR-9
TEST_F(RouterNode, ChangedTypeIsNotPushed)
{
  // A reflash changes led to i64 while the ROS parameter stays a bool:
  // no bool bytes go out as an i64.
    RouterFixture fixture("retype", remapped(), RouterParams{});
    fixture.handshake_with_params();
    ASSERT_TRUE(fixture.node()->has_parameter("led"));
    fixture.handshake_with_params(8u, true, true);
    EXPECT_TRUE(logged_has(fixture.logged(), "type changed"));
    EXPECT_TRUE(fixture.param_sets().empty());
}

// covers: PAR-9
TEST_F(RouterNode, NamelessDeclareIsSkipped)
{
    RouterFixture fixture("noname", remapped(), RouterParams{});
    fixture.handshake_with_params();
    EXPECT_TRUE(logged_has(fixture.logged(), "no name"));
    EXPECT_TRUE(fixture.node()->has_parameter("led")) << "the table around the gap still declares";
    EXPECT_TRUE(fixture.node()->has_parameter("ro"));
}

// covers: PAR-9
TEST_F(RouterNode, CollidingNodeParameterIsNotTracked)
{
    RouterFixture fixture("collide", remapped(), RouterParams{});
    fixture.node()->declare_parameter("led", true);
    fixture.handshake_with_params();
    const auto result = fixture.node()->set_parameters({rclcpp::Parameter("led", false)});
    ASSERT_EQ(result.size(), 1u);
    EXPECT_TRUE(result[0].successful) << result[0].reason;
    EXPECT_TRUE(fixture.param_sets().empty()) << "no SET goes out for a foreign parameter";
    EXPECT_TRUE(logged_has(fixture.logged(), "not tracked"));
}

// covers: PAR-9
TEST_F(RouterNode, RehandshakeRepushesTheCurrentValues)
{
    RouterFixture fixture("paramre", remapped(), RouterParams{});
    fixture.handshake_with_params();
    const auto result = fixture.node()->set_parameters({rclcpp::Parameter("led", false)});
    ASSERT_EQ(result.size(), 1u);
    ASSERT_TRUE(result[0].successful) << result[0].reason;
    fixture.drain();
  // The MCU reboots and announces the same table: the bridge walks it
  // again and pushes the current values back, in the writes the second
  // handshake leaves behind.
    bool repushed = false;
    for (const auto & unit : fixture.handshake_with_params(8u)) {
    const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u &&
      decoded[4] == 0x00u)
    {
      EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 5, decoded.end() - 2),
                      std::vector<std::uint8_t>{0x00u});
      repushed = true;
    }
    }
    EXPECT_TRUE(repushed) << "the current value goes out again after the re-handshake";
}

// covers: SES-47
TEST_F(RouterNode, RefusesAHelloWithAnUnexpectedNodeName)
{
    SessionConfig config;
    config.expected_node_name = "panel";
    RouterFixture fixture("badname", remapped(), RouterParams{}, 512u, true, config);
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 2u));
    EXPECT_EQ(fixture.router().publisher_count(), 0u) << "a mismatched HELLO starts no walk";
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    EXPECT_TRUE(logged_has(fixture.logged(), "panel")) << "the error names the expected node";
    EXPECT_FALSE(fixture.router().diagnostics().handshake_refused.empty())
        << "the refusal is reported in /diagnostics";
}

// covers: SES-48
TEST_F(RouterNode, NodeNameChangeRebuildsEndpointsAndPushesNoParams)
{
    RouterFixture fixture("nodename", remapped(), RouterParams{});
    fixture.handshake_with_params();
    const auto set_result = fixture.node()->set_parameters({rclcpp::Parameter("led", false)});
    ASSERT_EQ(set_result.size(), 1u);
    ASSERT_TRUE(set_result[0].successful) << set_result[0].reason;
    fixture.drain();
    ASSERT_TRUE(fixture.node()->has_parameter("led"));
    EXPECT_EQ(fixture.node()->get_parameter("led").as_bool(), false);
    const std::size_t creations_before = fixture.router().diagnostics().endpoint_creations;
  // One name goes missing before the swap, so the reset meets a tracked
  // name the node no longer declares.
    fixture.node()->undeclare_parameter("rate");
  // The MCU is swapped for another board with the same table: the bridge
  // treats it as new instead of reusing the old board's endpoints and
  // pushing its live values into the replacement.
    const std::vector<std::vector<std::uint8_t>> writes =
      fixture.handshake_with_params(8u, true, false, false, false, "other");
    EXPECT_GT(fixture.router().diagnostics().endpoint_creations, creations_before)
        << "the changed node rebuilds every endpoint";
    ASSERT_TRUE(fixture.node()->has_parameter("led"));
    EXPECT_EQ(fixture.node()->get_parameter("led").as_bool(), true)
        << "the new device starts from its own defaults";
    EXPECT_TRUE(fixture.node()->has_parameter("rate"))
        << "the name missing before the swap is declared again";
    bool pushed = false;
    for (const auto & unit : writes) {
    const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u) {
      pushed = true;
    }
    }
    EXPECT_FALSE(pushed) << "no previous parameter value goes out to the new device";
    EXPECT_EQ(fixture.router().diagnostics().mcu_params_lifetime, 5u)
        << "the swapped table re-declares without new lifetime slots";
  // Swapping back keeps the accounting flat too, and still pushes nothing.
    const std::size_t creations_before_back = fixture.router().diagnostics().endpoint_creations;
    const std::vector<std::vector<std::uint8_t>> back =
      fixture.handshake_with_params(9u, true, false, false, false, "node");
    EXPECT_GT(fixture.router().diagnostics().endpoint_creations, creations_before_back)
        << "the changed-back node rebuilds every endpoint again";
    EXPECT_EQ(fixture.node()->get_parameter("led").as_bool(), true);
    EXPECT_EQ(fixture.router().diagnostics().mcu_params_lifetime, 5u)
        << "swapping back still consumes no lifetime slot";
    for (const auto & unit : back) {
    const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
    EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kParamsTopic && decoded[2] == 0x03u)
        << "no previous parameter value goes out to the changed-back device";
    }
}

TEST_F(RouterNode, RejectsNonsenseParams)
{
    RouterParams no_depth;
    no_depth.qos_depth = 0;
    EXPECT_THROW(RouterFixture("p1", remapped(), no_depth), std::invalid_argument);
    RouterParams no_budget;
    no_budget.tx_budget_pct = 101;
    EXPECT_THROW(RouterFixture("p2", remapped(), no_budget), std::invalid_argument);
    RouterParams no_baud;
    no_baud.baud = 0;
    EXPECT_THROW(RouterFixture("p3", remapped(), no_baud), std::invalid_argument);
    RouterParams no_default;
    no_default.rate_default_hz = -1.0;
    EXPECT_THROW(RouterFixture("p4", remapped(), no_default), std::invalid_argument);
    RouterParams no_override;
    no_override.rate_limits["cmd_vel"] = -2.0;
    EXPECT_THROW(RouterFixture("p5", remapped(), no_override), std::invalid_argument);
    RouterParams negative_budget;
    negative_budget.tx_budget_pct = -1;
    EXPECT_THROW(RouterFixture("p6", remapped(), negative_budget), std::invalid_argument);
    RouterParams infinite_default;
    infinite_default.rate_default_hz = std::numeric_limits<double>::infinity();
    EXPECT_THROW(RouterFixture("p7", remapped(), infinite_default), std::invalid_argument);
    RouterParams infinite_override;
    infinite_override.rate_limits["cmd_vel"] = std::numeric_limits<double>::infinity();
    EXPECT_THROW(RouterFixture("p8", remapped(), infinite_override), std::invalid_argument);
    RouterParams no_cap;
    no_cap.max_mcu_params = 0u;
    EXPECT_THROW(RouterFixture("p10", remapped(), no_cap), std::invalid_argument);
    SessionConfig bad_session;
    bad_session.reconnect_period_ms = 0;
    EXPECT_THROW(RouterFixture("p9", remapped(), RouterParams{}, 512u, true, bad_session),
                 std::invalid_argument);
}

TEST_F(RouterNode, RejectsAnEmptySink)
{
    ManualClock clock;
    FakeTransport transport;
    auto node = std::make_shared<rclcpp::Node>("sink", "robot1");
    EXPECT_THROW(Router(
                     node->get_node_topics_interface(),
      [&transport]() {return std::unique_ptr<Transport>(new HelperLink(transport));}, clock,
                     clock, RouterParams{}, LogSink{}),
                 std::invalid_argument);
}

// One log payload ([LOG-1]): the level, the text as a string, then the value
// kind with no value.
std::vector<std::uint8_t> mcu_log_payload(std::uint8_t level, const std::string & text)
{
  std::vector<std::uint8_t> payload{level, static_cast<std::uint8_t>(text.size())};
  payload.insert(payload.end(), text.begin(), text.end());
  payload.push_back(0u);
  return payload;
}

TEST_F(RouterNode, ForwardsMcuLogLinesToTheirOwnSink)
{
    RouterFixture fixture("mcu_log", remapped(), RouterParams{});
    fixture.handshake();
    fixture.deliver_frame(2u, 0u, mcu_log_payload(30u, "hot"));
    fixture.deliver_frame(2u, 1u, mcu_log_payload(40u, "hotter"));
    ASSERT_EQ(fixture.mcu_logged().size(), 2u);
    EXPECT_EQ(fixture.mcu_logged()[0].first, SessionLog::kWarning);
    EXPECT_EQ(fixture.mcu_logged()[0].second, "hot");
    EXPECT_EQ(fixture.mcu_logged()[1].first, SessionLog::kError);
    EXPECT_EQ(fixture.mcu_logged()[1].second, "hotter");
    EXPECT_TRUE(logged_has(fixture.logged(), "connected: MCU node 'node'"));
    EXPECT_FALSE(logged_has(fixture.logged(), "hot")) << "MCU lines bypass the bridge sink";
}

TEST_F(RouterNode, FallsBackToTheLogSinkWithoutAnMcuSink)
{
    RouterFixture fixture("mcu_fallback", remapped(), RouterParams{}, 512u, false);
    fixture.handshake();
    fixture.deliver_frame(2u, 0u, mcu_log_payload(20u, "line"));
    EXPECT_TRUE(fixture.mcu_logged().empty());
    ASSERT_FALSE(fixture.logged().empty());
    EXPECT_EQ(fixture.logged().back(), "line");
    EXPECT_TRUE(logged_has(fixture.logged(), "connected: MCU node 'node'"));
}

TEST(RouterOverrides, ParsesTopicRates)
{
    const std::map<std::string, double> rates = parse_rate_overrides({"cmd_vel=20", "battery=0.5"});
    EXPECT_EQ(rates.size(), 2u);
    EXPECT_DOUBLE_EQ(rates.at("cmd_vel"), 20.0);
    EXPECT_DOUBLE_EQ(rates.at("battery"), 0.5);
}

TEST(RouterOverrides, MalformedEntriesThrowNamingTheEntry)
{
    for (const std::string & entry :
      {"bogus", "cmd_vel=-1", "again=1=2", "x==", "=5", "topic=", "fast=inf"})
    {
    SCOPED_TRACE(entry);
    try {
    parse_rate_overrides({entry});
    FAIL() << "a malformed entry opens no bridge";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find(entry), std::string::npos);
    }
    }
}

TEST(RouterOverrides, DuplicateTopicsThrowNamingTheEntry)
{
    try {
    parse_rate_overrides({"cmd_vel=20", "cmd_vel=30"});
    FAIL() << "a duplicate topic opens no bridge";
    } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("cmd_vel=30"), std::string::npos);
    }
}

namespace
{
std::size_t count_logged(const std::vector<std::string> & logged, const std::string & part)
{
  return static_cast<std::size_t>(std::count_if(logged.begin(), logged.end(),
    [&part](const std::string & line) {return line.find(part) != std::string::npos;}));
}
}  // namespace

TEST_F(RouterNode, OverridesNamingNoAnnouncedTopicWarnOncePerHandshake)
{
    RouterParams params;
    params.rate_limits = {{"cmd_vel", 5.0}, {"ghost", 5.0}};
    params.qos_overrides = {{"battery", QosOverride{}}, {"phantom", QosOverride{}}};
    RouterFixture fixture("unused", remapped(), std::move(params));
    fixture.handshake();
    EXPECT_EQ(count_logged(fixture.logged(), "ghost"), 1u);
    EXPECT_EQ(count_logged(fixture.logged(), "phantom"), 1u);
    EXPECT_EQ(count_logged(fixture.logged(), "names no announced topic"), 2u);
    fixture.handshake(0x01u, 8u);
    EXPECT_EQ(count_logged(fixture.logged(), "ghost"), 2u);
    EXPECT_EQ(count_logged(fixture.logged(), "phantom"), 2u);
    EXPECT_EQ(count_logged(fixture.logged(), "names no announced topic"), 4u);
}

TEST_F(RouterNode, MalformedLengthPrefixIsABadVarint)
{
  // A string length past the 16-bit wire limit is malformed, never a huge
  // allocation: the drop names the varint instead of going out. The frame
  // stays small, so the framer passes it to conversion.
    RouterFixture fixture("badlength", remapped(), RouterParams{});
    fixture.handshake(0x01u, 7u, true, 0x08u);
    std::vector<std::uint8_t> payload{0xF0u, 0xA2u, 0x04u};
    payload.insert(payload.end(), 10u, 0x78u);
    fixture.deliver_frame(RouterFixture::kLogText, 0u, payload);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(logged_has(fixture.logged(), "bad varint")) << "the drop names the varint";
    EXPECT_TRUE(logged_has(fixture.logged(), "log_text")) << "the drop names the topic";
}

TEST_F(RouterNode, OverlongArrayFromRosNamesOverBound)
{
  // A ROS sequence past the 64 KiB wire limit cannot pack, so the drop
  // names the bound instead of queueing.
    constexpr std::uint8_t kBig = 19u;
    RouterFixture fixture("bigarray", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(9u, 2u, 512u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    const std::array<std::uint8_t, 8> array_hash = installed_hash("std_msgs/msg/Int32MultiArray");
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kBig, 0x09u, array_hash.data(), "std_msgs/msg/Int32MultiArray", "big"));
    fixture.drain();
    ASSERT_EQ(fixture.router().subscription_count(), 1u) << "the array topic is subscribed";
    auto pub = fixture.node()->create_publisher<std_msgs::msg::Int32MultiArray>("big", 10);
    std_msgs::msg::Int32MultiArray array;
    array.data.assign(70000u, 1);
    pub->publish(array);
    spin_node(fixture.node());
    fixture.advance(1u);
    EXPECT_TRUE(logged_has(fixture.logged(), "over bound")) << "the drop names the bound";
    EXPECT_TRUE(logged_has(fixture.logged(), "big")) << "the drop names the topic";
}

TEST_F(RouterNode, IdenticalEmptyHandshakeRebuilds)
{
    RouterFixture fixture("empty", remapped(), RouterParams{});
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 0u, 512u));
    fixture.advance_past_boot_wait();
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    std::vector<std::uint8_t> ready = fixture.expect_one_frame();
    ASSERT_GE(ready.size(), 4u);
    EXPECT_EQ(ready[2], 0x06u) << "a READY";
    fixture.deliver_frame(kHelperControl, 1u, helper_hello(7u, 0u, 512u));
    EXPECT_EQ(fixture.router().publisher_count(), 0u);
    EXPECT_EQ(fixture.router().subscription_count(), 0u);
    ready = fixture.expect_one_frame();
    ASSERT_GE(ready.size(), 4u);
    EXPECT_EQ(ready[2], 0x06u) << "a second READY, not an early return";
}

TEST_F(RouterNode, DropsMcuFramesOnSubscriptionTopics)
{
    RouterFixture fixture("wrongdir", remapped(), RouterParams{});
    fixture.handshake();
    std::vector<geometry_msgs::msg::Twist> received;
    auto sub = fixture.node()->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10),
    [&received](const geometry_msgs::msg::Twist & msg) {received.push_back(msg);});
    fixture.deliver_frame(kCmdVel, 0u, std::vector<std::uint8_t>(48u, 0x00u));
    spin_node(fixture.node());
    EXPECT_TRUE(received.empty()) << "a host-to-MCU topic never publishes";
}

TEST_F(RouterNode, HoldsBackpressureOnAWedgedLink)
{
  // A 256-byte frame cap holds one 200-byte string per unit, so units and
  // frames stay one to one while the session saturates and refuses.
    RouterFixture fixture("wedged", remapped(), RouterParams{}, 256u);
    fixture.handshake(0x01u, 7u, true, 0x09u);
    EXPECT_EQ(fixture.router().subscription_count(), 2u) << "cmd_vel and log_text subscribed";
    fixture.block_link();
    auto pub = fixture.node()->create_publisher<std_msgs::msg::String>("log_text", 10);
    std_msgs::msg::String text;
    text.data = std::string(200u, 'l');
    for (int i = 0; i < 4; ++i) {
    pub->publish(text);
    spin_node(fixture.node());
    }
  // Each poll sends one frame into the blocked session; the first three
  // fill its 515-byte MCU window and the fourth is refused, so the pass
  // stops with that frame still queued. The steps are wide enough for the
  // bandwidth budget to cover one frame each.
    for (int i = 0; i < 10 && fixture.router().queued(RouterFixture::kLogText) > 1u; ++i) {
    fixture.advance(100u);
    }
    EXPECT_EQ(fixture.router().queued(RouterFixture::kLogText),
          1u) << "the refused frame stays queued";
    EXPECT_EQ(fixture.router().dropped(RouterFixture::kLogText),
          0u) << "the scheduler sheds nothing";
    EXPECT_TRUE(fixture.drain().empty()) << "nothing leaves while wedged";
    const auto wedged = fixture.router().next_deadline();
    ASSERT_TRUE(wedged.has_value());
    EXPECT_EQ(*wedged, std::chrono::milliseconds(3000))
        << "the heartbeat stands alone while the pacer holds for the link";
    fixture.allow_link();
    std::vector<std::vector<std::uint8_t>> user_units;
    for (int i = 0; i < 20 && user_units.size() < 4u; ++i) {
    fixture.advance(500u);
    for (const std::vector<std::uint8_t> & unit : fixture.drain()) {
      const std::vector<std::uint8_t> decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 4u && decoded[0] == RouterFixture::kLogText) {
        user_units.push_back(decoded);
      }
    }
    }
    ASSERT_EQ(user_units.size(), 4u) << "every queued frame flushes in order";
    EXPECT_EQ(user_units.front()[1], 0u) << "the first frame on a topic carries seq 0";
    EXPECT_EQ(user_units.back()[1], 3u) << "the refused frame goes out last with seq 3";
}

// The services proxy: MCU servers become ROS services, MCU calls become ROS
// clients, over the reliable channel (spec/protocol.md, 7.8).

// covers: SES-34, SVR-4, SVR-5, SVR-6
TEST_F(RouterNode, CallsTheMcuServiceAndReturnsItsAnswer)
{
  RouterFixture fixture("svc_call", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto future =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  // Spin until the packed empty request reaches the wire.
  const auto start = std::chrono::steady_clock::now();
  std::uint8_t req = 0u;
  bool found = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        req = decoded[4];
        found = true;
      }
    }
    if (found) {
      break;
    }
  }
  ASSERT_TRUE(found) << "the REQUEST never reached the wire";
  // The MCU answers ok with an empty message: packed true, empty string.
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x00u, req, 0x00u, 0x01u, 0x00u});
  // The answer needs one spin to reach the client future.
  spin_node(fixture.node());
  ASSERT_EQ(future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = future.get();
  EXPECT_TRUE(response->success);
  EXPECT_TRUE(response->message.empty());
}

// covers: SVR-4, ENC-12
TEST_F(RouterNode, PacksTheRosCallNarrowOn32BitDoubleMcus)
{
  RouterFixture fixture("svc_narrow_ros", remapped(), RouterParams{});
  // Bit 4 says the MCU double is 32 bits, so every float64 travels narrow.
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x5Cu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_service_hash("sensor_msgs/srv/SetCameraInfo");
  fixture.deliver_frame(kServicesTopic, 0u,
    helper_service_declare(0u, 0x00u, hash.data(), "sensor_msgs/srv/SetCameraInfo", "cam"));
  fixture.deliver_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
  auto client = fixture.node()->create_client<sensor_msgs::srv::SetCameraInfo>("cam");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto request = std::make_shared<sensor_msgs::srv::SetCameraInfo::Request>();
  for (std::size_t i = 0; i < request->camera_info.k.size(); ++i) {
    request->camera_info.k[i] = static_cast<double>(i) + 1.0;
  }
  auto future = client->async_send_request(request);
  // Spin until the packed request reaches the wire.
  const auto start = std::chrono::steady_clock::now();
  std::uint8_t req = 0u;
  std::vector<std::uint8_t> wire_payload;
  bool found = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        req = decoded[4];
        EXPECT_EQ(decoded[5], 0x00u) << "the REQUEST names the cam service";
        wire_payload =
          std::vector<std::uint8_t>(decoded.begin() + 6u, decoded.end() - 2u);
        found = true;
      }
    }
    if (found) {
      break;
    }
  }
  ASSERT_TRUE(found) << "the REQUEST never reached the wire";
  // The reference converter packs the same request narrow: the K array as
  // binary32, which is shorter than the wide form.
  Converter converter;
  std::vector<std::uint8_t> want;
  const ConvertResult packed_request = converter.pack_from_struct(
      "sensor_msgs/srv/SetCameraInfo_Request", true, request.get(), want);
  ASSERT_EQ(packed_request.fail, ConvertFail::kNone);
  EXPECT_EQ(wire_payload, want) << "the ROS call packs wide on a 32-bit-double MCU";
  // The MCU answers ok: the narrow answer unpacks back into the client.
  sensor_msgs::srv::SetCameraInfo_Response answer;
  answer.success = true;
  answer.status_message = "ok";
  std::vector<std::uint8_t> packed_answer;
  const ConvertResult packed_response = converter.pack_from_struct(
      "sensor_msgs/srv/SetCameraInfo_Response", true, &answer, packed_answer);
  ASSERT_EQ(packed_response.fail, ConvertFail::kNone);
  std::vector<std::uint8_t> frame{kHelperSvcResponse, 0x00u, req, 0x00u};
  frame.insert(frame.end(), packed_answer.begin(), packed_answer.end());
  fixture.deliver_frame(kServicesTopic, 0u, frame);
  spin_node(fixture.node());
  ASSERT_EQ(future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = future.get();
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->status_message, "ok");
}

// covers: SES-19, SES-34, SVR-8
TEST_F(RouterNode, RehandshakeAnswersTheInflightRosCall)
{
    RouterFixture fixture("svc_rehs", remapped(), RouterParams{});
    fixture.handshake_with_services();
    auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
    auto future =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  // Spin until the packed empty request reaches the wire.
    const auto start = std::chrono::steady_clock::now();
    bool found = false;
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        found = true;
      }
    }
    if (found) {
      break;
    }
    }
    ASSERT_TRUE(found) << "the REQUEST never reached the wire";
  // A second call queues behind the in-flight one: the link carries one
  // frame at a time ([SVR-4], [SVR-10]).
    auto queued =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
    }
    for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
        << "the queued call stays queued while one is in flight";
    }
  // No ROS server on trigger: the MCU call waits like the timeout test.
    fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u});
    fixture.advance(100u);
    spin_node(fixture.node());
  // A HELLO while connected re-handshakes before anyone answers: every
  // dropped waiter must be retired, never left hanging.
    fixture.handshake_with_services();
  // The answers need spins to reach the client futures: the rebuilt
  // service churns discovery between the send and the take.
    const auto answered_at = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - answered_at < std::chrono::seconds(10)) {
    spin_node(fixture.node());
    if (future.wait_for(std::chrono::seconds(0)) == std::future_status::ready &&
      queued.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
      break;
    }
    }
    ASSERT_EQ(future.wait_for(std::chrono::seconds(0)), std::future_status::ready)
      << "the re-handshake orphaned the ROS call";
    ASSERT_EQ(queued.wait_for(std::chrono::seconds(0)), std::future_status::ready)
      << "the re-handshake orphaned the queued call";
    EXPECT_FALSE(future.get()->success) << "the dropped call reports failure";
    EXPECT_FALSE(queued.get()->success) << "the dropped queued call reports failure";
  // Past the MCU call timeout the retired req answers nothing late.
    for (int i = 0; i < 12; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x00u});
    }
    for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u)
        << "no late answer for the retired MCU call";
    }
}

// covers: SES-34, SVR-4, SVR-5
TEST_F(RouterNode, ForwardsTheMcuCallAndAnswersIt)
{
  RouterFixture fixture("svc_forward", remapped(), RouterParams{});
  bool called = false;
  auto server = fixture.node()->create_service<std_srvs::srv::Trigger>("trigger",
      [&called](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        called = true;
        response->success = true;
        response->message = "ok";
      });
  fixture.handshake_with_services();
  for (int i = 0; i < 50; ++i) {
    spin_node(fixture.node());
  }
  auto probe = fixture.node()->create_client<std_srvs::srv::Trigger>("trigger");
  ASSERT_TRUE(probe->wait_for_service(std::chrono::seconds(10)));
  for (int i = 0; i < 50; ++i) {
    spin_node(fixture.node());
  }
  // The MCU calls index 1 with an empty Trigger request under req 7.
  fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u});
  const auto start = std::chrono::steady_clock::now();
  bool answered = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    if (!called) {
      continue;
    }
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u && decoded[5] == 0x00u)
      {
        // Packed true and "ok".
        const std::vector<std::uint8_t> want{0x01u, 0x02u, 'o', 'k'};
        EXPECT_EQ(
          std::vector<std::uint8_t>(decoded.begin() + 6u, decoded.end() - 2u), want);
        answered = true;
      }
    }
    if (answered) {
      break;
    }
  }
  EXPECT_TRUE(called) << "the ROS server never saw the call";
  EXPECT_TRUE(answered) << "the RESPONSE never reached the wire";
}

// covers: SVR-5, SVR-6, ENC-12
TEST_F(RouterNode, UnpacksTheMcuCallNarrowOn32BitDoubleMcus)
{
  RouterFixture fixture("svc_narrow_mcu", remapped(), RouterParams{});
  std::array<double, 9> seen_k{};
  bool seen = false;
  auto server = fixture.node()->create_service<sensor_msgs::srv::SetCameraInfo>("camcall",
      [&](const std::shared_ptr<sensor_msgs::srv::SetCameraInfo::Request> request,
      std::shared_ptr<sensor_msgs::srv::SetCameraInfo::Response> response) {
        seen_k = request->camera_info.k;
        seen = true;
        response->success = true;
        response->status_message = "ok";
    });
  // Bit 4 says the MCU double is 32 bits, so every float64 travels narrow.
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x5Cu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_service_hash("sensor_msgs/srv/SetCameraInfo");
  fixture.deliver_frame(kServicesTopic, 0u,
    helper_service_declare(0u, 0x01u, hash.data(), "sensor_msgs/srv/SetCameraInfo", "camcall"));
  fixture.deliver_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
  for (int i = 0; i < 50; ++i) {
    spin_node(fixture.node());
  }
  // The MCU calls with a narrow-packed request: the K array as binary32.
  sensor_msgs::srv::SetCameraInfo_Request mcu_request;
  for (std::size_t i = 0; i < mcu_request.camera_info.k.size(); ++i) {
    mcu_request.camera_info.k[i] = static_cast<double>(i) + 1.0;
  }
  Converter converter;
  std::vector<std::uint8_t> packed_request;
  const ConvertResult packed_call = converter.pack_from_struct(
      "sensor_msgs/srv/SetCameraInfo_Request", true, &mcu_request, packed_request);
  ASSERT_EQ(packed_call.fail, ConvertFail::kNone);
  std::vector<std::uint8_t> call{kHelperSvcRequest, 0x00u, 0x07u, 0x00u};
  call.insert(call.end(), packed_request.begin(), packed_request.end());
  fixture.deliver_frame(kServicesTopic, 0u, call);
  // The ROS answer packs narrow too: the same bytes the reference
  // converter produces.
  sensor_msgs::srv::SetCameraInfo_Response ros_answer;
  ros_answer.success = true;
  ros_answer.status_message = "ok";
  std::vector<std::uint8_t> want_answer;
  const ConvertResult packed_response = converter.pack_from_struct(
      "sensor_msgs/srv/SetCameraInfo_Response", true, &ros_answer, want_answer);
  ASSERT_EQ(packed_response.fail, ConvertFail::kNone);
  const auto start = std::chrono::steady_clock::now();
  std::vector<std::uint8_t> wire_answer;
  bool answered = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    if (!seen) {
      continue;
    }
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u && decoded[5] == 0x00u)
      {
        wire_answer =
          std::vector<std::uint8_t>(decoded.begin() + 6u, decoded.end() - 2u);
        answered = true;
      }
    }
    if (answered) {
      break;
    }
  }
  EXPECT_TRUE(seen) << "the ROS server never saw the call";
  for (std::size_t i = 0; i < seen_k.size(); ++i) {
    EXPECT_DOUBLE_EQ(seen_k[i], static_cast<double>(i) + 1.0);
  }
  ASSERT_TRUE(answered) << "the RESPONSE never reached the wire";
  EXPECT_EQ(wire_answer, want_answer) << "the ROS answer packs wide on a 32-bit-double MCU";
}

// covers: SES-34, SVR-8
TEST_F(RouterNode, TimesOutAnUnansweredMcuCall)
{
  RouterFixture fixture("svc_timeout", remapped(), RouterParams{});
  fixture.handshake_with_services();
  // No ROS server: the call goes out, and the host timeout answers busy.
  fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u});
  for (int i = 0; i < 12; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x00u});
  }
  bool busy = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
      decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u && decoded[5] == 0x03u)
    {
      busy = true;
    }
  }
  EXPECT_TRUE(busy) << "no busy RESPONSE after the timeout";
}

// covers: SES-34, SVR-7
TEST_F(RouterNode, RefusesUnusableServices)
{
  // An unknown type is refused, and no ROS endpoint is created.
  RouterFixture bad_type("svc_badtype", remapped(), RouterParams{});
  bad_type.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
  bad_type.advance_past_boot_wait();
  bad_type.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  bad_type.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> zero{};
  bad_type.deliver_frame(kServicesTopic, 0u,
    helper_service_declare(0u, 0x00u, zero.data(), "nope/msg/Nope", "bad"));
  bad_type.deliver_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
  bool refused = false;
  for (const auto & unit : bad_type.drain()) {
    const auto decoded = bad_type.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
      decoded[2] == kHelperSvcStatus && decoded[4] == 0x00u && decoded[5] == 0x01u)
    {
      refused = true;
    }
  }
  EXPECT_TRUE(refused) << "no STATUS 1 for the unknown type";
  auto probe = bad_type.node()->create_client<std_srvs::srv::Trigger>("bad");
  EXPECT_FALSE(probe->wait_for_service(std::chrono::milliseconds(200)));
}

// covers: SES-34, SVR-7
TEST_F(RouterNode, RefusesServicesWithoutNodeInterfaces)
{
  RouterFixture fixture("svc_noiface", remapped(), RouterParams{},
    512u, true, SessionConfig(), true, false);
  fixture.handshake_with_services();
  for (int i = 0; i < 12; ++i) {
    fixture.advance(150u);
    spin_node(fixture.node());
  }
  // Neither the server nor the client endpoint exists.
  auto reset = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  auto trigger = fixture.node()->create_client<std_srvs::srv::Trigger>("trigger");
  EXPECT_FALSE(reset->wait_for_service(std::chrono::milliseconds(200)));
  EXPECT_FALSE(trigger->wait_for_service(std::chrono::milliseconds(200)));
  EXPECT_TRUE(logged_has(fixture.logged(), "no endpoint"));
}

// covers: SES-34, SVR-7, SES-50
TEST_F(RouterNode, RefusesServicesWithUnusableNames)
{
  RouterFixture fixture("svc_badname", remapped(), RouterParams{});
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
  fixture.deliver_frame(kServicesTopic, 0u,
    helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "9bad"));
  fixture.deliver_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
  // The rcl service name is unusable, so the verdict refuses it before
  // any endpoint exists.
  bool refused = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
      decoded[2] == kHelperSvcStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
    {
      refused = true;
    }
  }
  EXPECT_TRUE(refused) << "an invalid service name gets SVC_STATUS 3";
  const auto services = fixture.node()->get_service_names_and_types();
  EXPECT_TRUE(services.find("9bad") == services.end());
  EXPECT_TRUE(logged_has(fixture.logged(), "invalid"));
}

// covers: SVR-4, SVR-5
TEST_F(RouterNode, AnswersTheSecondServerAfterTheFirst)
{
  RouterFixture fixture("svc_two", remapped(), RouterParams{});
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
  fixture.deliver_frame(kServicesTopic, 0u,
    helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "reset"));
  fixture.deliver_frame(kServicesTopic, 1u,
    helper_service_declare(1u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "reset2"));
  fixture.deliver_frame(kServicesTopic, 2u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x02u, 0x01u});
  auto first = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  auto second = fixture.node()->create_client<std_srvs::srv::Trigger>("reset2");
  ASSERT_TRUE(first->wait_for_service(std::chrono::seconds(10)));
  ASSERT_TRUE(second->wait_for_service(std::chrono::seconds(10)));
  auto answer1 = first->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  std::uint8_t first_req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        first_req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // The first answer clears the first route: the second answer scans past
  // it to the second route.
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x00u, first_req, 0x00u, 0x01u, 0x00u});
  // The answer needs one spin to reach the client future.
  spin_node(fixture.node());
  ASSERT_EQ(answer1.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  // The ack frees the stream for the second route behind it.
  fixture.deliver_frame(kAckTopic, 0u, {kServicesTopic, 0x00u});
  // The second server runs its own route, told apart by its index.
  auto answer2 = second->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  requested = false;
  std::uint8_t second_req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(20)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest && decoded[5] == 0x01u)
      {
        second_req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  fixture.deliver_frame(kServicesTopic, 1u,
    {kHelperSvcResponse, 0x01u, second_req, 0x00u, 0x01u, 0x00u});
  // The answer needs one spin to reach the client future.
  spin_node(fixture.node());
  ASSERT_EQ(answer2.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  EXPECT_TRUE(answer2.get()->success);
}

// covers: SVR-5, SVR-6
TEST_F(RouterNode, AnswersDefaultWhenTheMcuAnswerDoesNotUnpack)
{
  RouterFixture fixture("svc_badpayload", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto future =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  std::uint8_t req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // A boolean out of range never unpacks: the caller gets the default.
  fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcResponse, 0x00u, req, 0x00u, 0x02u});
  // The answer needs one spin to reach the client future.
  spin_node(fixture.node());
  ASSERT_EQ(future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = future.get();
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(response->message.empty());
}

// covers: SVR-5, SVR-6
TEST_F(RouterNode, AnswersDefaultWhenTheMcuReportsBusy)
{
  RouterFixture fixture("svc_msubusy", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto future =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  std::uint8_t req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // A busy MCU answers nothing itself: the caller gets the default.
  fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcResponse, 0x00u, req, 0x03u});
  // The answer needs one spin to reach the client future.
  spin_node(fixture.node());
  ASSERT_EQ(future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = future.get();
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(response->message.empty());
}

// covers: SVR-4, SVR-10
// covers: SVR-4, SVR-10
TEST_F(RouterNode, PromotesThePendingCallWhenTheAckArrives)
{
  RouterFixture fixture("svc_pending", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto first =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  std::uint8_t first_req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        first_req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // A second call while the first is still outstanding waits behind it in
  // the router, so nothing new reaches the wire for it yet.
  auto second =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
        << "the queued call never reaches the wire";
    }
  }
  // The MCU answers the first call without acking it: answered but still
  // outstanding, so the pumped second call waits in the pending slot.
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x00u, first_req, 0x00u, 0x01u, 0x00u});
  spin_node(fixture.node());
  ASSERT_EQ(first.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  EXPECT_TRUE(first.get()->success) << "the first answer completes its caller";
  for (int i = 0; i < 2; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest && decoded[4] != first_req)
        << "the pending call never reaches the wire";
    }
  }
  // The late ack frees the stream and the pending call goes out next.
  fixture.deliver_frame(kAckTopic, 0u, {kServicesTopic, 0x00u});
  const auto stop = std::chrono::steady_clock::now();
  bool promoted = false;
  std::uint8_t second_req = 0u;
  while (std::chrono::steady_clock::now() - stop < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest && decoded[4] != first_req)
      {
        EXPECT_EQ(decoded[3], 0x01u) << "the promoted call takes the next rel_seq";
        second_req = decoded[4];
        promoted = true;
      }
    }
    if (promoted) {
      break;
    }
  }
  ASSERT_TRUE(promoted) << "the ack promotes the pending call";
  // The MCU answers the promoted call under the next rel_seq of its own
  // stream; the answer completes the waiting future.
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x01u, second_req, 0x00u, 0x01u, 0x00u});
  spin_node(fixture.node());
  ASSERT_EQ(second.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = second.get();
  EXPECT_TRUE(response->success);
  EXPECT_TRUE(response->message.empty());
  (void)first;
}

// covers: SVR-8, SVR-10
TEST_F(RouterNode, DropsTheUnackedCallAndPromotesThePendingOne)
{
  RouterFixture fixture("svc_giveup", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto first =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  std::uint8_t first_req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        first_req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  auto second =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  // The MCU answers the first call without acking it: answered but still
  // outstanding, so the pumped second call waits in the pending slot.
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x00u, first_req, 0x00u, 0x01u, 0x00u});
  spin_node(fixture.node());
  ASSERT_EQ(first.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  EXPECT_TRUE(first.get()->success) << "the first answer completes its caller";
  // Acks for a stranger rel_seq keep the link alive without freeing the
  // stream. The first three polls only resend the first frame; the fourth
  // spends the last retry and drops it, promoting the pending call.
  for (int i = 0; i < 3; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(
      kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x07u});
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest && decoded[4] != first_req)
        << "the pending call never reaches the wire";
    }
  }
  fixture.advance(500u);
  spin_node(fixture.node());
  fixture.deliver_frame(kAckTopic, 3u, {kServicesTopic, 0x07u});
  EXPECT_TRUE(logged_has(fixture.logged(), "no ack for the service frame"))
    << "the unacked frame is dropped and counted";
  // The drop promotes the pending call: it reaches the wire now.
  const std::uint8_t second_req =
    static_cast<std::uint8_t>(first_req + 1u);
  bool promoted = false;
  for (int i = 4; i < 6 && !promoted; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(
      kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x07u});
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest && decoded[4] == second_req)
      {
        EXPECT_EQ(decoded[3], 0x01u) << "the promoted call takes the next rel_seq";
        promoted = true;
      }
    }
  }
  ASSERT_TRUE(promoted) << "the drop promotes the pending call";
  fixture.deliver_frame(kAckTopic, 6u, {kServicesTopic, 0x01u});
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x01u, second_req, 0x00u, 0x01u, 0x00u});
  spin_node(fixture.node());
  ASSERT_EQ(second.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = second.get();
  EXPECT_TRUE(response->success);
  EXPECT_TRUE(response->message.empty());
  (void)first;
}

// covers: SVR-4
TEST_F(RouterNode, RefusesTheCallThatExceedsTheFrameCap)
{
  RouterFixture fixture("svc_big", remapped(), RouterParams{});
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_service_hash("sensor_msgs/srv/SetCameraInfo");
  fixture.deliver_frame(kServicesTopic, 0u,
    helper_service_declare(0u, 0x00u, hash.data(), "sensor_msgs/srv/SetCameraInfo", "cam"));
  fixture.deliver_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
  auto client = fixture.node()->create_client<sensor_msgs::srv::SetCameraInfo>("cam");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  // A packed request larger than the announced frame fits no channel, so
  // the send refuses it straight away.
  auto request = std::make_shared<sensor_msgs::srv::SetCameraInfo::Request>();
  request->camera_info.distortion_model = std::string(600u, 'd');
  auto future = client->async_send_request(request);
  const auto start = std::chrono::steady_clock::now();
  bool answered = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    if (future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      answered = true;
      break;
    }
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
        << "the oversize call never reaches the wire";
    }
  }
  ASSERT_TRUE(answered);
  const auto refused = future.get();
  EXPECT_FALSE(refused->success);
  EXPECT_TRUE(refused->status_message.empty());
  EXPECT_TRUE(logged_has(fixture.logged(), "refused the ROS call"));
}

// covers: SVR-4
TEST_F(RouterNode, DropsTheFourthCallWhileOneIsInflight)
{
  RouterFixture fixture("svc_overload", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto first =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  std::uint8_t first_req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        first_req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // Three more calls queue behind the outstanding one; the fourth exceeds
  // the queue and is answered empty straight away.
  auto queued_a =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  auto queued_b =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  auto queued_c =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  auto dropped =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto stop = std::chrono::steady_clock::now();
  bool answered = false;
  while (std::chrono::steady_clock::now() - stop < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    if (dropped.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      answered = true;
      break;
    }
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest && decoded[4] != first_req)
        << "the queued calls never reach the wire";
    }
  }
  ASSERT_TRUE(answered);
  const auto refused = dropped.get();
  EXPECT_FALSE(refused->success);
  EXPECT_TRUE(refused->message.empty());
  EXPECT_TRUE(logged_has(fixture.logged(), "overloaded"));
  EXPECT_FALSE(
    queued_a.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
  EXPECT_FALSE(
    queued_b.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
  EXPECT_FALSE(
    queued_c.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
  (void)first;
}

// covers: SVR-5, SVR-6
TEST_F(RouterNode, DropsTheMcuCallThatDoesNotUnpack)
{
  RouterFixture fixture("svc_badmcu", remapped(), RouterParams{});
  fixture.handshake_with_services();
  // A junk byte behind the empty Trigger request never unpacks: the router
  // reports a bad payload without calling ROS.
  fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u, 0x02u});
  const auto start = std::chrono::steady_clock::now();
  bool answered = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u && decoded[5] == 0x02u)
      {
        answered = true;
      }
    }
    if (answered) {
      break;
    }
  }
  EXPECT_TRUE(answered) << "no bad-payload RESPONSE for the unpackable call";
  EXPECT_TRUE(logged_has(fixture.logged(), "dropped MCU call"));
}

// covers: SVR-4
TEST_F(RouterNode, RefusesTheRosAnswerThatExceedsTheFrameCap)
{
  RouterFixture fixture("svc_biganswer", remapped(), RouterParams{});
  auto server = fixture.node()->create_service<std_srvs::srv::Trigger>("trigger",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
        response->message = std::string(1000u, 'd');
    });
  fixture.handshake_with_services();
  for (int i = 0; i < 50; ++i) {
    spin_node(fixture.node());
  }
  // The ROS answer packs, but the frame it needs fits no channel, so the
  // send refuses it and nothing reaches the wire.
  fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u});
  const auto start = std::chrono::steady_clock::now();
  bool refused = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    if (logged_has(fixture.logged(), "refused the ROS answer")) {
      refused = true;
      break;
    }
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u)
        << "the refused answer never reaches the wire";
    }
  }
  EXPECT_TRUE(refused);
  (void)server;
}

// covers: SVR-4, SVR-10
TEST_F(RouterNode, DropsARosRequestThatDoesNotPack)
{
  RouterFixture fixture("svc_badros", remapped(), RouterParams{});
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_service_hash("sensor_msgs/srv/SetCameraInfo");
  fixture.deliver_frame(kServicesTopic, 0u,
    helper_service_declare(0u, 0x00u, hash.data(), "sensor_msgs/srv/SetCameraInfo", "cam"));
  fixture.deliver_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x01u, 0x01u});
  auto client = fixture.node()->create_client<sensor_msgs::srv::SetCameraInfo>("cam");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  // A string past the wire length passes the middleware but never packs,
  // so the take drops the call straight away.
  auto request = std::make_shared<sensor_msgs::srv::SetCameraInfo::Request>();
  request->camera_info.distortion_model = std::string(70000u, 'd');
  auto future = client->async_send_request(request);
  // Spin until the take drops it: no REQUEST reaches the wire.
  const auto start = std::chrono::steady_clock::now();
  bool answered = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    if (future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      answered = true;
      break;
    }
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
        << "the unpackable call never reaches the wire";
    }
  }
  ASSERT_TRUE(answered);
  const auto dropped = future.get();
  EXPECT_FALSE(dropped->success);
  EXPECT_TRUE(dropped->status_message.empty());
  EXPECT_TRUE(logged_has(fixture.logged(), "dropped ROS request"));
}

// covers: SVR-8
TEST_F(RouterNode, AnswersEmptyWhenTheMcuNeverAnswers)
{
  RouterFixture fixture("svc_rostimeout", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto future =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // The MCU stays silent: acks keep the link alive past the call timeout.
  for (int i = 0; i < 12; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x00u});
  }
  ASSERT_EQ(future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  const auto response = future.get();
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(response->message.empty());
}

// covers: SVR-5
TEST_F(RouterNode, ReportsBusyWhenTheRosAnswerDoesNotPack)
{
  bool called = false;
  RouterFixture fixture("svc_nulanswer", remapped(), RouterParams{});
  // A message past the wire length passes the middleware but never packs,
  // so the router answers the MCU call busy instead.
  auto server = fixture.node()->create_service<std_srvs::srv::Trigger>("trigger",
      [&called](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        called = true;
        response->success = true;
        response->message = std::string(70000u, 'd');
    });
  fixture.handshake_with_services();
  for (int i = 0; i < 50; ++i) {
    spin_node(fixture.node());
  }
  fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u});
  const auto start = std::chrono::steady_clock::now();
  bool busy = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u && decoded[5] == 0x03u)
      {
        busy = true;
      }
    }
    if (busy) {
      break;
    }
  }
  EXPECT_TRUE(called) << "the ROS server never saw the call";
  EXPECT_TRUE(busy) << "no busy RESPONSE for the unpackable answer";
}

// covers: SVR-5, SVR-10
TEST_F(RouterNode, HoldsTheRosAnswerWhileTheLinkIsBusy)
{
  RouterFixture fixture("svc_holdanswer", remapped(), RouterParams{});
  auto server = fixture.node()->create_service<std_srvs::srv::Trigger>("trigger",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
        response->message = "ok";
    });
  fixture.handshake_with_services();
  for (int i = 0; i < 50; ++i) {
    spin_node(fixture.node());
  }
  auto caller = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(caller->wait_for_service(std::chrono::seconds(10)));
  auto outstanding =
    caller->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // The MCU calls while the host call is outstanding: the ROS answer packs,
  // but the busy stream holds it behind the outstanding frame.
  fixture.deliver_frame(kServicesTopic, 1u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u});
  // The ROS round trip takes a few polls; retries of the host frame pass
  // through while the held answer stays queued behind it.
  for (int i = 0; i < 25; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u)
        << "the held answer never reaches the wire";
    }
  }
  // The ack frees the stream and the held answer goes out next.
  fixture.deliver_frame(kAckTopic, 0u, {kServicesTopic, 0x00u});
  const auto stop = std::chrono::steady_clock::now();
  bool promoted = false;
  while (std::chrono::steady_clock::now() - stop < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u && decoded[5] == 0x00u)
      {
        promoted = true;
      }
    }
    if (promoted) {
      break;
    }
  }
  EXPECT_TRUE(promoted) << "the ack promotes the held answer";
  (void)outstanding;
  (void)server;
}

// covers: SVR-5, SVR-8
TEST_F(RouterNode, IgnoresALateResponseAfterTheCallTimedOut)
{
  RouterFixture fixture("svc_late", remapped(), RouterParams{});
  fixture.handshake_with_services();
  auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
  auto first =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto start = std::chrono::steady_clock::now();
  bool requested = false;
  std::uint8_t first_req = 0u;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        first_req = decoded[4];
        requested = true;
      }
    }
    if (requested) {
      break;
    }
  }
  ASSERT_TRUE(requested);
  // Wrong-rel acks keep the link alive without freeing the stream: the
  // call times out while the MCU stays silent.
  for (int i = 0; i < 11; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(
      kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x07u});
    if (first.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      break;
    }
  }
  ASSERT_EQ(first.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  EXPECT_FALSE(first.get()->success) << "the silent call times out empty";
  EXPECT_TRUE(logged_has(fixture.logged(), "the MCU never answered"));
  // The MCU's late RESPONSE matches nothing and is ignored.
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x00u, first_req, 0x00u, 0x01u, 0x00u});
  spin_node(fixture.node());
  // The stream is not wedged: the ack frees it and a new call completes.
  fixture.deliver_frame(kAckTopic, 11u, {kServicesTopic, 0x00u});
  auto second =
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto stop = std::chrono::steady_clock::now();
  bool promoted = false;
  std::uint8_t second_req = 0u;
  while (std::chrono::steady_clock::now() - stop < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest && decoded[4] != first_req)
      {
        second_req = decoded[4];
        promoted = true;
      }
    }
    if (promoted) {
      break;
    }
  }
  ASSERT_TRUE(promoted);
  fixture.deliver_frame(kServicesTopic, 1u,
    {kHelperSvcResponse, 0x01u, second_req, 0x00u, 0x01u, 0x00u});
  spin_node(fixture.node());
  ASSERT_EQ(second.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  EXPECT_TRUE(second.get()->success);
}

// The bridge as the ROS 2 action server for one MCU action: goals reach the
// MCU over the reliable channel, and feedback, cancel and result come back
// (spec/protocol.md, 7.9; SES-35).
// covers: SES-35, ACT-2, ACT-3

std::array<std::uint8_t, 8> installed_action_hash(const std::string & type)
{
  const ActionTypes types(type);
  return types.type_hash();
}

// The link never times out under the test's manual clock: each poll
// advances it 20 ms, so a default timeout would drop the session mid-goal.
SessionConfig action_session_config()
{
  SessionConfig config;
  config.link_timeout_ms = 3600000;
  return config;
}

// A handshake announcing one LookupTransform action "spin", with the
// installed hash. Time stays off the HELLO so no PING disturbs the capture.
void handshake_with_actions(RouterFixture & fixture)
{
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kServicesTopic, 0u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.deliver_frame(kHelperActions, 1u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
}

// One LookupTransform goal asking for "base" in "odom".
tf2_msgs::action::LookupTransform_Goal make_spin_goal()
{
  tf2_msgs::action::LookupTransform_Goal goal;
  goal.target_frame = "base";
  goal.source_frame = "odom";
  return goal;
}

// The packed wire form of one introspection struct, for the scripted MCU.
std::vector<std::uint8_t> pack_action(
  const std::string & type, const void *storage, Converter & converter)
{
  std::vector<std::uint8_t> packed;
  const ConvertResult result = converter.pack_from_struct(type, false, storage, packed);
  EXPECT_EQ(result.fail, ConvertFail::kNone);
  return packed;
}

// Spins the node and the router until a future is ready, or the timeout
// expires: ROS futures only complete while the node spins.
template<typename FutureT>
bool spin_until_ready(RouterFixture & fixture, FutureT & future)
{
  const auto start = std::chrono::steady_clock::now();
  while (future.wait_for(std::chrono::seconds(0)) != std::future_status::ready &&
    std::chrono::steady_clock::now() - start < std::chrono::seconds(10))
  {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

// Spins until the wire carries an ACT_GOAL, or the timeout expires.
bool wait_for_wire_goal(
  RouterFixture & fixture, std::uint8_t & goal_seq, std::vector<std::uint8_t> & payload)
{
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActGoal)
      {
        goal_seq = decoded[4];
        payload = std::vector<std::uint8_t>(decoded.begin() + 6, decoded.end() - 2);
        return true;
      }
    }
  }
  return false;
}

// One crafted UUID: the last byte names it, the rest stays zero.
std::array<std::uint8_t, 16> raw_uuid(std::uint8_t last)
{
  std::array<std::uint8_t, 16> uuid{};
  uuid.back() = last;
  return uuid;
}

// A raw rcl client for one LookupTransform action: typed clients always mint
// fresh UUIDs and name their own goal, so only raw requests can carry a
// duplicate, a foreign or a missing id.
class RawSpinClient
{
public:
  explicit RawSpinClient(rclcpp::Node::SharedPtr node, const std::string & name)
  : node_(node)
  {
    node_handle_ = node->get_node_base_interface()->get_rcl_node_handle();
    const rosidl_action_type_support_t * type_support =
      ROSIDL_GET_ACTION_TYPE_SUPPORT(tf2_msgs, LookupTransform);
    if (type_support == nullptr) {
      return;
    }
    rcl_action_client_options_t options = rcl_action_client_get_default_options();
    if (rcl_action_client_init(&client_, node_handle_, type_support, name.c_str(), &options) !=
      RCL_RET_OK)
    {
      rcl_reset_error();
      return;
    }
    if (!tf2_msgs__action__LookupTransform_SendGoal_Request__init(&goal_request_) ||
      !tf2_msgs__action__LookupTransform_SendGoal_Response__init(&goal_response_) ||
      !action_msgs__srv__CancelGoal_Request__init(&cancel_request_) ||
      !action_msgs__srv__CancelGoal_Response__init(&cancel_response_) ||
      !tf2_msgs__action__LookupTransform_GetResult_Request__init(&result_request_) ||
      !tf2_msgs__action__LookupTransform_GetResult_Response__init(&result_response_))
    {
      return;
    }
    valid_ = true;
  }

  ~RawSpinClient()
  {
    if (!valid_) {
      return;
    }
    tf2_msgs__action__LookupTransform_SendGoal_Request__fini(&goal_request_);
    tf2_msgs__action__LookupTransform_SendGoal_Response__fini(&goal_response_);
    action_msgs__srv__CancelGoal_Request__fini(&cancel_request_);
    action_msgs__srv__CancelGoal_Response__fini(&cancel_response_);
    tf2_msgs__action__LookupTransform_GetResult_Request__fini(&result_request_);
    tf2_msgs__action__LookupTransform_GetResult_Response__fini(&result_response_);
    EXPECT_EQ(rcl_action_client_fini(&client_, node_handle_), RCL_RET_OK);
  }

  RawSpinClient(const RawSpinClient &) = delete;
  RawSpinClient & operator=(const RawSpinClient &) = delete;

  bool valid() const
  {
    return valid_;
  }

  // Spins until the router's action server answers discovery.
  bool wait_for_server(RouterFixture & fixture)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
      fixture.advance(20u);
      spin_node(fixture.node());
      bool available = false;
      if (rcl_action_server_is_available(node_handle_, &client_, &available) == RCL_RET_OK &&
        available)
      {
        return true;
      }
      rcl_reset_error();
    }
    return false;
  }

  bool send_goal(const std::array<std::uint8_t, 16> & uuid, std::int64_t & seq)
  {
    std::memcpy(goal_request_.goal_id.uuid, uuid.data(), uuid.size());
    if (!rosidl_runtime_c__String__assign(&goal_request_.goal.target_frame, "base") ||
      !rosidl_runtime_c__String__assign(&goal_request_.goal.source_frame, "odom"))
    {
      return false;
    }
    return rcl_action_send_goal_request(&client_, &goal_request_, &seq) == RCL_RET_OK;
  }

  bool send_cancel(
    const std::array<std::uint8_t, 16> & uuid, std::int32_t sec, std::uint32_t nanosec,
    std::int64_t & seq)
  {
    std::memcpy(cancel_request_.goal_info.goal_id.uuid, uuid.data(), uuid.size());
    cancel_request_.goal_info.stamp.sec = sec;
    cancel_request_.goal_info.stamp.nanosec = nanosec;
    return rcl_action_send_cancel_request(&client_, &cancel_request_, &seq) == RCL_RET_OK;
  }

  bool send_result(const std::array<std::uint8_t, 16> & uuid, std::int64_t & seq)
  {
    std::memcpy(result_request_.goal_id.uuid, uuid.data(), uuid.size());
    return rcl_action_send_result_request(&client_, &result_request_, &seq) == RCL_RET_OK;
  }

  // Spins until the goal response arrives, or the timeout expires.
  bool wait_goal_response(RouterFixture & fixture, bool & accepted)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
      fixture.advance(20u);
      spin_node(fixture.node());
      rmw_request_id_t header{};
      if (rcl_action_take_goal_response(&client_, &header, &goal_response_) == RCL_RET_OK) {
        accepted = goal_response_.accepted;
        return true;
      }
      rcl_reset_error();
    }
    return false;
  }

  // Spins until the cancel response arrives, or the timeout expires.
  bool wait_cancel_response(RouterFixture & fixture, std::int8_t & return_code)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
      fixture.advance(20u);
      spin_node(fixture.node());
      rmw_request_id_t header{};
      if (rcl_action_take_cancel_response(&client_, &header, &cancel_response_) == RCL_RET_OK) {
        return_code = cancel_response_.return_code;
        return true;
      }
      rcl_reset_error();
    }
    return false;
  }

  // The acceptance stamp of the last taken goal response.
  std::int32_t accept_sec() const
  {
    return goal_response_.stamp.sec;
  }

  std::uint32_t accept_nanosec() const
  {
    return goal_response_.stamp.nanosec;
  }

  // Spins until the result response arrives, or the timeout expires.
  bool wait_result_response(RouterFixture & fixture, std::int8_t & status)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
      fixture.advance(20u);
      spin_node(fixture.node());
      rmw_request_id_t header{};
      if (rcl_action_take_result_response(&client_, &header, &result_response_) == RCL_RET_OK) {
        status = result_response_.status;
        return true;
      }
      rcl_reset_error();
    }
    return false;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rcl_node_t * node_handle_ = nullptr;
  rcl_action_client_t client_ = rcl_action_get_zero_initialized_client();
  tf2_msgs__action__LookupTransform_SendGoal_Request goal_request_{};
  tf2_msgs__action__LookupTransform_SendGoal_Response goal_response_{};
  action_msgs__srv__CancelGoal_Request cancel_request_{};
  action_msgs__srv__CancelGoal_Response cancel_response_{};
  tf2_msgs__action__LookupTransform_GetResult_Request result_request_{};
  tf2_msgs__action__LookupTransform_GetResult_Response result_response_{};
  bool valid_ = false;
};

// A raw rcl client for one Trigger service: it sends the same bytes a typed
// client sends, proving the helper drives service servers too.
class RawTriggerClient
{
public:
  explicit RawTriggerClient(rclcpp::Node::SharedPtr node, const std::string & name)
  : node_(node)
  {
    node_handle_ = node->get_node_base_interface()->get_rcl_node_handle();
    rcl_client_options_t options = rcl_client_get_default_options();
    if (rcl_client_init(
        &client_, node_handle_, ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), name.c_str(),
        &options) != RCL_RET_OK)
    {
      rcl_reset_error();
      return;
    }
    if (!std_srvs__srv__Trigger_Request__init(&request_) ||
      !std_srvs__srv__Trigger_Response__init(&response_))
    {
      return;
    }
    valid_ = true;
  }

  ~RawTriggerClient()
  {
    if (!valid_) {
      return;
    }
    std_srvs__srv__Trigger_Request__fini(&request_);
    std_srvs__srv__Trigger_Response__fini(&response_);
    EXPECT_EQ(rcl_client_fini(&client_, node_handle_), RCL_RET_OK);
  }

  RawTriggerClient(const RawTriggerClient &) = delete;
  RawTriggerClient & operator=(const RawTriggerClient &) = delete;

  bool valid() const
  {
    return valid_;
  }

  bool wait_for_service(RouterFixture & fixture)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
      fixture.advance(20u);
      spin_node(fixture.node());
      bool available = false;
      if (rcl_service_server_is_available(node_handle_, &client_, &available) == RCL_RET_OK &&
        available)
      {
        return true;
      }
      rcl_reset_error();
    }
    return false;
  }

  bool send(std::int64_t & seq)
  {
    request_.structure_needs_at_least_one_member = 0u;
    return rcl_send_request(&client_, &request_, &seq) == RCL_RET_OK;
  }

  // Spins until the service response arrives, or the timeout expires.
  bool wait_response(RouterFixture & fixture, bool & success)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
      fixture.advance(20u);
      spin_node(fixture.node());
      rmw_request_id_t header{};
      if (rcl_take_response(&client_, &header, &response_) == RCL_RET_OK) {
        success = response_.success;
        return true;
      }
      rcl_reset_error();
    }
    return false;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rcl_node_t * node_handle_ = nullptr;
  rcl_client_t client_ = rcl_get_zero_initialized_client();
  std_srvs__srv__Trigger_Request request_{};
  std_srvs__srv__Trigger_Response response_{};
  bool valid_ = false;
};

// Spins until the wire carries an ACT_CANCEL for the seq, or the timeout expires.
bool wait_for_wire_cancel(RouterFixture & fixture, std::uint8_t seq)
{
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel && decoded[4] == seq)
      {
        return true;
      }
    }
  }
  return false;
}

// Spins through the takes, collecting every drained wire unit, so a test can
// assert that a refused ROS request never reached the MCU.
std::vector<std::vector<std::uint8_t>> collect_wire(RouterFixture & fixture, int polls)
{
  std::vector<std::vector<std::uint8_t>> decoded_frames;
  for (int i = 0; i < polls; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      decoded_frames.push_back(fixture.checked_decode(unit));
    }
  }
  return decoded_frames;
}

bool wire_has_cancel(const std::vector<std::vector<std::uint8_t>> & frames)
{
  return std::any_of(
    frames.begin(), frames.end(), [](const std::vector<std::uint8_t> & decoded) {
      return decoded.size() >= 7u && decoded[0] == kHelperActions &&
             decoded[2] == kHelperActCancel;
    });
}

// A second goal reusing the first goal's id reaches the MCU and is accepted
// there, but rcl still tracks the id, so the ROS goal is refused.
// covers: SES-35, ACT-4
TEST_F(RouterNode, RejectsADuplicateGoalId)
{
  RouterFixture fixture("act_dupgoal", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  RawSpinClient client(fixture.node(), "spin");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_server(fixture));
  const std::array<std::uint8_t, 16> uuid = raw_uuid(0x11u);
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send_goal(uuid, seq));
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  bool accepted = false;
  ASSERT_TRUE(client.wait_goal_response(fixture, accepted));
  EXPECT_TRUE(accepted);

  // The terminal RESULT retires the ROS goal, but rcl still tracks its id.
  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, goal_seq, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 3u, frame);

  // The duplicate reaches the wire with a fresh seq and is refused by rcl.
  std::uint8_t dup_seq = 0xFFu;
  ASSERT_TRUE(client.send_goal(uuid, seq));
  ASSERT_TRUE(wait_for_wire_goal(fixture, dup_seq, payload));
  EXPECT_NE(dup_seq, goal_seq);
  fixture.deliver_frame(kHelperActions, 4u, {kHelperActGoalResp, 0x02u, dup_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x02u});
  ASSERT_TRUE(client.wait_goal_response(fixture, accepted));
  EXPECT_FALSE(accepted) << "a reused goal id is refused";
  EXPECT_TRUE(logged_has(fixture.logged(), "the goal id is already tracked"));
}

// A result request naming another goal's id answers unknown: the live goal
// is untouched and keeps running.
// covers: SES-35, ACT-6
TEST_F(RouterNode, RejectsAResultForAnotherGoal)
{
  RouterFixture fixture("act_badresult", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  RawSpinClient client(fixture.node(), "spin");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_server(fixture));
  const std::array<std::uint8_t, 16> uuid = raw_uuid(0x22u);
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send_goal(uuid, seq));
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  bool accepted = false;
  ASSERT_TRUE(client.wait_goal_response(fixture, accepted));
  ASSERT_TRUE(accepted);

  ASSERT_TRUE(client.send_result(raw_uuid(0x23u), seq));
  std::int8_t status = -1;
  ASSERT_TRUE(client.wait_result_response(fixture, status));
  EXPECT_EQ(status, 0) << "a result for another goal answers unknown";
}

// A result request with no live goal answers unknown instead of waiting.
// covers: SES-35, ACT-6
TEST_F(RouterNode, RejectsAResultWithNoLiveGoal)
{
  RouterFixture fixture("act_noresult", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  RawSpinClient client(fixture.node(), "spin");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_server(fixture));
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send_result(raw_uuid(0x33u), seq));
  std::int8_t status = -1;
  ASSERT_TRUE(client.wait_result_response(fixture, status));
  EXPECT_EQ(status, 0) << "a result with no live goal answers unknown";
}

// A cancel naming another goal's id is refused without touching the MCU.
// covers: SES-35, ACT-5
TEST_F(RouterNode, RejectsACancelForAnotherGoal)
{
  RouterFixture fixture("act_badecancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  RawSpinClient client(fixture.node(), "spin");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_server(fixture));
  const std::array<std::uint8_t, 16> uuid = raw_uuid(0x44u);
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send_goal(uuid, seq));
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  bool accepted = false;
  ASSERT_TRUE(client.wait_goal_response(fixture, accepted));
  ASSERT_TRUE(accepted);

  ASSERT_TRUE(client.send_cancel(raw_uuid(0x45u), 0, 1u, seq));
  std::int8_t return_code = -1;
  ASSERT_TRUE(client.wait_cancel_response(fixture, return_code));
  EXPECT_EQ(return_code, 2) << "a cancel for another goal is refused";
  for (int i = 0; i < 10; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      EXPECT_FALSE(
        decoded.size() >= 7u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel)
        << "the refused cancel never reaches the wire";
    }
  }
}

// A cancel with no live goal is refused without touching the MCU.
// covers: SES-35, ACT-5
TEST_F(RouterNode, RejectsACancelWithNoLiveGoal)
{
  RouterFixture fixture("act_nocancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  RawSpinClient client(fixture.node(), "spin");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_server(fixture));
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send_cancel(raw_uuid(0x55u), 0, 1u, seq));
  std::int8_t return_code = -1;
  ASSERT_TRUE(client.wait_cancel_response(fixture, return_code));
  EXPECT_EQ(return_code, 2) << "a cancel with no live goal is refused";
  EXPECT_FALSE(wire_has_cancel(collect_wire(fixture, 10)))
    << "the refused cancel never reaches the wire";
}

// Cancels naming the live goal with stamps older than its acceptance are
// refused: the goal started after each cancel was written, whether the
// stamp lags by seconds or by one nanosecond.
// covers: SES-35, ACT-5
TEST_F(RouterNode, RejectsACancelWithAStaleStamp)
{
  RouterFixture fixture("act_stalecancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  RawSpinClient client(fixture.node(), "spin");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_server(fixture));
  const std::array<std::uint8_t, 16> uuid = raw_uuid(0x66u);
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send_goal(uuid, seq));
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  bool accepted = false;
  ASSERT_TRUE(client.wait_goal_response(fixture, accepted));
  ASSERT_TRUE(accepted);

  ASSERT_TRUE(client.send_cancel(uuid, 0, 1u, seq));
  std::int8_t return_code = -1;
  ASSERT_TRUE(client.wait_cancel_response(fixture, return_code));
  EXPECT_EQ(return_code, 2) << "a cancel seconds older than the goal is refused";
  // The boot wait puts the acceptance past the first second, so one
  // nanosecond less still names the same second.
  ASSERT_GT(client.accept_nanosec(), 1u);
  ASSERT_TRUE(client.send_cancel(uuid, client.accept_sec(), client.accept_nanosec() - 1u, seq));
  ASSERT_TRUE(client.wait_cancel_response(fixture, return_code));
  EXPECT_EQ(return_code, 2) << "a cancel one nanosecond older than the goal is refused";
  EXPECT_FALSE(wire_has_cancel(collect_wire(fixture, 10)))
    << "the refused cancels never reach the wire";
}

// A cancel naming the live goal with a stamp past its acceptance matches and
// reaches the MCU like any other cancel.
// covers: SES-35, ACT-5
TEST_F(RouterNode, ForwardsACancelWithAFutureStamp)
{
  RouterFixture fixture("act_futurecancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  RawSpinClient client(fixture.node(), "spin");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_server(fixture));
  const std::array<std::uint8_t, 16> uuid = raw_uuid(0x77u);
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send_goal(uuid, seq));
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  bool accepted = false;
  ASSERT_TRUE(client.wait_goal_response(fixture, accepted));
  ASSERT_TRUE(accepted);

  ASSERT_TRUE(client.send_cancel(uuid, 0x40000000, 0u, seq));
  EXPECT_TRUE(wait_for_wire_cancel(fixture, goal_seq))
    << "the future-stamped cancel reaches the wire";
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActCancelResp, 0x01u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x01u});
  std::int8_t return_code = -1;
  ASSERT_TRUE(client.wait_cancel_response(fixture, return_code));
  EXPECT_EQ(return_code, 0) << "the accepted cancel answers done";
}

// A Trigger call through the raw client reaches the MCU and returns its
// answer, the same path the typed client drives.
// covers: SES-34, SVR-4, SVR-5, SVR-6
TEST_F(RouterNode, CallsTheMcuServiceThroughARawClient)
{
  RouterFixture fixture("svc_raw", remapped(), RouterParams{});
  fixture.handshake_with_services();
  RawTriggerClient client(fixture.node(), "reset");
  ASSERT_TRUE(client.valid());
  ASSERT_TRUE(client.wait_for_service(fixture));
  std::int64_t seq = 0;
  ASSERT_TRUE(client.send(seq));
  // Spin until the packed empty request reaches the wire.
  const auto start = std::chrono::steady_clock::now();
  std::uint8_t req = 0u;
  bool found = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        req = decoded[4];
        found = true;
      }
    }
    if (found) {
      break;
    }
  }
  ASSERT_TRUE(found) << "the REQUEST never reached the wire";
  // The MCU answers ok with an empty message: packed true, empty string.
  fixture.deliver_frame(kServicesTopic, 0u,
    {kHelperSvcResponse, 0x00u, req, 0x00u, 0x01u, 0x00u});
  bool success = false;
  ASSERT_TRUE(client.wait_response(fixture, success));
  EXPECT_TRUE(success);
}

// A CANCEL_RESP with no cancel pending names nothing: it is a stale
// duplicate and is ignored without touching any route.
// covers: ACT-5
TEST_F(RouterNode, IgnoresACancelResponseWithNoPendingCancel)
{
  RouterFixture fixture("stray_cancel", remapped(), RouterParams{});
  handshake_with_actions(fixture);
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActCancelResp, 0x00u, 0x00u, 0x00u});
  spin_node(fixture.node());
  EXPECT_TRUE(
    std::all_of(fixture.logged().begin(), fixture.logged().end(),
    [](const std::string & line) {
      return line.find(": qos ") != std::string::npos ||
             line.find("connected: MCU node") != std::string::npos;
      }))
    << "a stray cancel response stays silent";
}

// covers: SES-35, ACT-2, ACT-3, ACT-8
TEST_F(RouterNode, AcceptsAGoalAndStreamsFeedbackAndResult)
{
  RouterFixture fixture("act_goal", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
  Converter converter;
  const auto spin_goal = make_spin_goal();
  const auto want = pack_action(
    "tf2_msgs/action/LookupTransform_Goal", &spin_goal, converter);

  bool feedback_seen = false;
  rclcpp_action::Client<tf2_msgs::action::LookupTransform>::SendGoalOptions options;
  options.feedback_callback =
    [&feedback_seen](rclcpp_action::ClientGoalHandle<
      tf2_msgs::action::LookupTransform>::SharedPtr,
    const std::shared_ptr<const tf2_msgs::action::LookupTransform_Feedback> &) {
      feedback_seen = true;
    };
  auto goal_handle = client->async_send_goal(make_spin_goal(), options);
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  EXPECT_EQ(goal_seq, 0x00u);
  EXPECT_EQ(payload, want);
  // The MCU accepts goal 0.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  const auto handle = goal_handle.get();
  ASSERT_NE(handle, nullptr);

  // The status array names the live goal: executing now, succeeded at
  // the end. The bridge publishes it on change and periodically.
  std::vector<action_msgs::msg::GoalStatusArray> statuses;
  auto status_sub = fixture.node()->create_subscription<action_msgs::msg::GoalStatusArray>(
    "spin/_action/status", 10,
    [&statuses](action_msgs::msg::GoalStatusArray::SharedPtr message) {
      statuses.push_back(*message);
    });
  const auto status_shows = [&](std::int8_t want) {
      const auto start = std::chrono::steady_clock::now();
      while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
        fixture.advance(20u);
        spin_node(fixture.node());
        for (const auto & array : statuses) {
          for (const auto & entry : array.status_list) {
            if (entry.goal_info.goal_id.uuid == handle->get_goal_id() &&
              entry.status == want)
            {
              return true;
            }
          }
        }
      }
      return false;
    };
  EXPECT_TRUE(status_shows(2)) << "the status array never showed the goal executing";

  // Empty feedback rides best effort with no ack. Drain first: the ack
  // answering the MCU's GOAL_RESP is still queued behind the link.
  static_cast<void>(fixture.drain());
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActFeedback, 0x00u, 0x00u});
  const auto start = std::chrono::steady_clock::now();
  while (!feedback_seen && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_TRUE(feedback_seen);
  bool acked = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (!decoded.empty() && decoded[0] == kAckTopic) {
      acked = true;
    }
  }
  EXPECT_FALSE(acked) << "feedback is never acked";

  // The result completes the ROS goal as succeeded.
  tf2_msgs::action::LookupTransform_Result result;
  result.transform.header.frame_id = "b";
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  auto result_future = client->async_get_result(handle);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, 0x00u, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 4u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  const auto wrapped = result_future.get();
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(wrapped.result->transform.header.frame_id, "b");
  EXPECT_TRUE(status_shows(4)) << "the status array never showed the goal succeeded";
}

// A ROS goal on an idle link must reach the wire without waiting for the
// timer: the action waker sees the request arrive and kicks the transmit
// path, so the take sends it on the kick instead of the next pass.
TEST_F(RouterNode, TransmitTakesQueuedGoalsWithNoTimerPass)
{
  RouterFixture fixture("kick_act", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  KickHarness harness(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
  Converter converter;
  const auto spin_goal = make_spin_goal();
  const auto want = pack_action(
    "tf2_msgs/action/LookupTransform_Goal", &spin_goal, converter);
  auto goal_handle = client->async_send_goal(make_spin_goal());
  ASSERT_TRUE(spin_until_kicked(fixture, harness))
      << "the action waker must kick the transmit path";
  fire_kick(harness);
  bool found = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
      decoded[2] == kHelperActGoal)
    {
      EXPECT_EQ(std::vector<std::uint8_t>(decoded.begin() + 6, decoded.end() - 2), want);
      found = true;
    }
  }
  EXPECT_TRUE(found) << "the ACT_GOAL must reach the wire on the kick";
}

// covers: SES-35, ACT-4
TEST_F(RouterNode, AcceptsAThirdGoalWithTwoRetiredHandles)
{
  RouterFixture fixture("act_next", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
  Converter converter;

  auto first = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  const auto first_handle = first.get();
  ASSERT_NE(first_handle, nullptr);
  tf2_msgs::action::LookupTransform_Result result;
  result.transform.header.frame_id = "b";
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  auto first_result = client->async_get_result(first_handle);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, goal_seq, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 3u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, first_result));
  EXPECT_EQ(first_result.get().code, rclcpp_action::ResultCode::SUCCEEDED);

  std::vector<action_msgs::msg::GoalStatusArray> statuses;
  auto status_sub = fixture.node()->create_subscription<action_msgs::msg::GoalStatusArray>(
    "spin/_action/status", 10,
    [&statuses](action_msgs::msg::GoalStatusArray::SharedPtr message) {
      statuses.push_back(*message);
    });
  auto second = client->async_send_goal(make_spin_goal());
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 4u, {kHelperActGoalResp, 0x02u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x01u});
  ASSERT_TRUE(spin_until_ready(fixture, second));
  const auto second_handle = second.get();
  ASSERT_NE(second_handle, nullptr);
  const auto start = std::chrono::steady_clock::now();
  bool executing = false;
  while (!executing && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & array : statuses) {
      for (const auto & entry : array.status_list) {
        if (entry.goal_info.goal_id.uuid == second_handle->get_goal_id() && entry.status == 2) {
          executing = true;
        }
      }
    }
  }
  EXPECT_TRUE(executing) << "the status array never showed the second goal executing";
  auto second_result = client->async_get_result(second_handle);
  frame = {kHelperActResult, 0x03u, goal_seq, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 5u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, second_result));
  EXPECT_EQ(second_result.get().code, rclcpp_action::ResultCode::SUCCEEDED);

  // A third goal retires the second beside the first: terminal goals stay
  // tracked far past this test, so two retired handles are held at once
  // without waiting for the rcl expiry path.
  auto third = client->async_send_goal(make_spin_goal());
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActGoalResp, 0x04u, goal_seq, 0x00u});
  fixture.deliver_frame(kAckTopic, 6u, {kHelperActions, 0x02u});
  ASSERT_TRUE(spin_until_ready(fixture, third));
  const auto third_handle = third.get();
  ASSERT_NE(third_handle, nullptr);
  const auto third_start = std::chrono::steady_clock::now();
  executing = false;
  while (!executing && std::chrono::steady_clock::now() - third_start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & array : statuses) {
      for (const auto & entry : array.status_list) {
        if (entry.goal_info.goal_id.uuid == third_handle->get_goal_id() && entry.status == 2) {
          executing = true;
        }
      }
    }
  }
  EXPECT_TRUE(executing) << "the status array never showed the third goal executing";
  auto third_result = client->async_get_result(third_handle);
  frame = {kHelperActResult, 0x05u, goal_seq, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 7u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, third_result));
  EXPECT_EQ(third_result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

// covers: SES-35, ACT-4
TEST_F(RouterNode, DestroyingTheRouterWithAnActiveGoalFreesItsHandle)
{
  {
    RouterFixture fixture("act_live", remapped(), RouterParams{},
      512u, true, action_session_config());
    handshake_with_actions(fixture);
    auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
      fixture.node(), "spin");
    ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
    auto goal_handle = client->async_send_goal(make_spin_goal());
    std::uint8_t goal_seq = 0xFFu;
    std::vector<std::uint8_t> payload;
    ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
    fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
    fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
    ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
    ASSERT_NE(goal_handle.get(), nullptr) << "the goal stays active as the router dies";
  }
}

// A handshake announcing one LookupTransform action on a 32-bit-double
// MCU: the features byte carries bit 4, so every float64 travels narrow.
void handshake_with_narrow_actions(RouterFixture & fixture)
{
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xDCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kServicesTopic, 0u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.deliver_frame(kHelperActions, 1u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
}

// covers: SES-35, ACT-6, ENC-12
TEST_F(RouterNode, UnpacksANarrowActionResult)
{
  RouterFixture fixture("act_narrow", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_narrow_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  // The result carries 32-bit doubles, as the narrow MCU packs them.
  tf2_msgs::action::LookupTransform_Result result;
  result.transform.transform.translation.x = 1.0;
  result.transform.transform.translation.y = 2.0;
  Converter converter;
  std::vector<std::uint8_t> packed;
  const ConvertResult packed_result = converter.pack_from_struct(
    "tf2_msgs/action/LookupTransform_Result", true, &result, packed);
  ASSERT_EQ(packed_result.fail, ConvertFail::kNone);
  auto result_future = client->async_get_result(goal_handle.get());
  std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, 0x00u, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 4u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  const auto wrapped = result_future.get();
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_DOUBLE_EQ(wrapped.result->transform.transform.translation.x, 1.0);
  EXPECT_DOUBLE_EQ(wrapped.result->transform.transform.translation.y, 2.0);
}

// covers: SES-35, ACT-4
TEST_F(RouterNode, RejectsAGoalTheMcuRefuses)
{
  RouterFixture fixture("act_reject", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  // The MCU refuses goal 0.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  EXPECT_EQ(goal_handle.get(), nullptr) << "a refused goal completes with no handle";
}

// covers: SES-35
TEST_F(RouterNode, RejectsASecondGoalWhileOneIsActive)
{
  RouterFixture fixture("act_second", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto first = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  ASSERT_NE(first.get(), nullptr);

  // A second goal while one is active never reaches the wire.
  auto second = client->async_send_goal(make_spin_goal());
  const auto start = std::chrono::steady_clock::now();
  bool second_wire = false;
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActGoal)
      {
        second_wire = true;
      }
    }
  }
  EXPECT_FALSE(second_wire) << "the bridge rejects the second goal itself";
  ASSERT_TRUE(spin_until_ready(fixture, second));
  EXPECT_EQ(second.get(), nullptr) << "a rejected goal completes with no handle";
}

// covers: SES-35, ACT-5, ACT-8
TEST_F(RouterNode, CancelsAnActiveGoal)
{
  RouterFixture fixture("act_cancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  const auto handle = goal_handle.get();
  ASSERT_NE(handle, nullptr);

  auto cancel = client->async_cancel_goal(handle);
  // The cancel reaches the wire for goal 0.
  bool cancel_wire = false;
  const auto start = std::chrono::steady_clock::now();
  while (!cancel_wire && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel && decoded[4] == 0x00u)
      {
        cancel_wire = true;
      }
    }
  }
  ASSERT_TRUE(cancel_wire) << "the CANCEL never reached the wire";
  // A second cancel while the first is still with the MCU answers at once
  // instead of queuing behind it.
  auto cancel_again = client->async_cancel_goal(handle);
  ASSERT_TRUE(spin_until_ready(fixture, cancel_again));
  EXPECT_EQ(cancel_again.get()->return_code, 0)
    << "an already-canceling goal reports no new cancel";
  // A CANCEL_RESP for another seq applies to no pending cancel.
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActCancelResp, 0x01u, 0x09u, 0x00u});
  EXPECT_FALSE(cancel.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
  // The MCU accepts the cancel.
  fixture.deliver_frame(kHelperActions, 4u, {kHelperActCancelResp, 0x02u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x02u});
  ASSERT_TRUE(spin_until_ready(fixture, cancel));

  // The canceled result completes the ROS goal as canceled.
  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  auto result_future = client->async_get_result(handle);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x03u, 0x00u, 0x05u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 5u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::CANCELED);
}

// covers: SES-35, ACT-5
TEST_F(RouterNode, CancelsAllGoalsWithAZeroUuid)
{
  RouterFixture fixture("act_cancelall", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  // Cancel-all carries a zero uuid: it matches the live goal by id and by
  // the zero stamp meaning any time.
  auto cancel = client->async_cancel_all_goals();
  bool cancel_wire = false;
  const auto start = std::chrono::steady_clock::now();
  while (!cancel_wire && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel && decoded[4] == 0x00u)
      {
        cancel_wire = true;
      }
    }
  }
  ASSERT_TRUE(cancel_wire) << "the cancel-all never reached the wire";
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActCancelResp, 0x01u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x01u});
  ASSERT_TRUE(spin_until_ready(fixture, cancel));
}

// covers: SES-35, ACT-9
TEST_F(RouterNode, AbortsTheGoalWhenTheLinkResets)
{
  RouterFixture fixture("act_abort", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  const auto handle = goal_handle.get();
  ASSERT_NE(handle, nullptr);
  auto result_future = client->async_get_result(handle);

  // The MCU resets mid-goal: a new HELLO and a full re-handshake. The
  // empty parameter and service walks end at index 0; the action walk ends
  // at index 1 after the one DECLARE.
  fixture.deliver_frame(kHelperControl, 5u, helper_hello(0x4445u, 1u, 512u, 0xCCu));
  fixture.deliver_frame(kHelperControl, 6u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 1u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 5u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.deliver_frame(kHelperActions, 6u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
  EXPECT_EQ(fixture.router().diagnostics().link_state, "connected")
    << "the re-handshake never completed";
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::ABORTED);
  // Asking again after the re-handshake finds no trace of the old goal: the
  // client itself refuses the forgotten goal.
  EXPECT_THROW(
    {[[maybe_unused]] auto retake = client->async_get_result(handle);},
    rclcpp_action::exceptions::UnknownGoalHandleError);
}

// Spins until the wire carries an ACT_GOAL for one action, or the timeout
// expires.
bool wait_for_indexed_goal(
  RouterFixture & fixture, std::uint8_t & index, std::uint8_t & goal_seq)
{
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActGoal)
      {
        index = decoded[5];
        goal_seq = decoded[4];
        return true;
      }
    }
  }
  return false;
}

// covers: SES-35, ACT-7
TEST_F(RouterNode, RefusesAnUnknownActionType)
{
  RouterFixture fixture("act_badtype", remapped(), RouterParams{},
    512u, true, action_session_config());
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kServicesTopic, 0u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> zero{};
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, zero.data(), "nope/action/Nope", "bad"));
  fixture.deliver_frame(kHelperActions, 1u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "bad");
  EXPECT_FALSE(client->wait_for_action_server(std::chrono::milliseconds(200)));
  EXPECT_TRUE(logged_has(fixture.logged(), "unknown type"));
}

// covers: SES-35, ACT-1
TEST_F(RouterNode, RefusesAnActionWithAMismatchedHash)
{
  RouterFixture fixture("act_badhash", remapped(), RouterParams{},
    512u, true, action_session_config());
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kServicesTopic, 0u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  // A known type with a corrupted hash is a mismatch, not an unknown type:
  // the bridge knows the type but the MCU's copy differs.
  std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  hash[0] ^= 0xFFu;
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.deliver_frame(kHelperActions, 1u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  EXPECT_FALSE(client->wait_for_action_server(std::chrono::milliseconds(200)));
}

// covers: SES-35, SES-50, ACT-7
TEST_F(RouterNode, RefusesAnActionWithAnUnusableName)
{
  RouterFixture fixture("act_badname", remapped(), RouterParams{},
    512u, true, action_session_config());
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kServicesTopic, 0u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  // The rcl action name is unusable, so the verdict refuses it before any
  // endpoint exists.
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "9bad!"));
  fixture.deliver_frame(kHelperActions, 1u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
  bool refused = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
      decoded[2] == kHelperActStatus && decoded[4] == 0x00u && decoded[5] == 0x03u)
    {
      refused = true;
    }
  }
  EXPECT_TRUE(refused) << "an invalid action name gets ACT_STATUS 3";
  EXPECT_TRUE(logged_has(fixture.logged(), "invalid"));
}

// covers: SES-35
TEST_F(RouterNode, RefusesActionsWithoutNodeInterfaces)
{
  RouterFixture fixture("act_noiface", remapped(), RouterParams{},
    512u, true, action_session_config(), true, false);
  handshake_with_actions(fixture);
  // Same-tick polls hit the repair spacing: the route still fails, so the
  // retry waits instead of hammering the creation.
  for (int i = 0; i < 3; ++i) {
    fixture.advance(0u);
    spin_node(fixture.node());
  }
  for (int i = 0; i < 12; ++i) {
    fixture.advance(150u);
    spin_node(fixture.node());
  }
  // Neither the action server nor any ROS endpoint exists.
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  EXPECT_FALSE(client->wait_for_action_server(std::chrono::milliseconds(200)));
  EXPECT_TRUE(logged_has(fixture.logged(), "no endpoint"));
}

// A handshake announcing two LookupTransform actions, "spin" and "spin2".
void handshake_with_two_actions(RouterFixture & fixture)
{
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kServicesTopic, 0u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.deliver_frame(kHelperActions, 1u,
    helper_action_declare(1u, hash.data(), "tf2_msgs/action/LookupTransform", "spin2"));
  fixture.deliver_frame(kHelperActions, 2u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x02u, 0x01u});
}

// covers: SES-35, ACT-2, ACT-3, ACT-4, ACT-6, ACT-8
TEST_F(RouterNode, RunsTwoActionsWithUniqueWireGoals)
{
  RouterFixture fixture("act_two", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_two_actions(fixture);
  auto first_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  auto second_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin2");
  ASSERT_TRUE(first_client->wait_for_action_server(std::chrono::seconds(10)));
  ASSERT_TRUE(second_client->wait_for_action_server(std::chrono::seconds(10)));

  auto first = first_client->async_send_goal(make_spin_goal());
  std::uint8_t first_index = 0xFFu;
  std::uint8_t first_seq = 0xFFu;
  ASSERT_TRUE(wait_for_indexed_goal(fixture, first_index, first_seq));
  EXPECT_EQ(first_index, 0x00u);
  EXPECT_EQ(first_seq, 0x00u);
  // Ack promptly like a real MCU: the reliable channel carries one frame
  // at a time, so the second GOAL waits behind an unacked first.
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x00u});
  auto second = second_client->async_send_goal(make_spin_goal());
  // Wait for the second action's GOAL specifically: the first goal's
  // reliable retransmits may still be on the wire.
  std::uint8_t second_index = 0xFFu;
  std::uint8_t second_seq = 0xFFu;
  const auto start = std::chrono::steady_clock::now();
  while (second_index != 0x01u &&
    std::chrono::steady_clock::now() - start < std::chrono::seconds(10))
  {
    if (!wait_for_indexed_goal(fixture, second_index, second_seq)) {
      break;
    }
  }
  EXPECT_EQ(second_index, 0x01u) << "each action walks its own wire index";
  EXPECT_EQ(second_seq, 0x01u) << "the bridge skips seqs live on other actions";
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x01u});

  // The MCU accepts and completes both, each answered on its own seq.
  fixture.deliver_frame(kHelperActions, 5u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActGoalResp, 0x01u, 0x01u, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  ASSERT_TRUE(spin_until_ready(fixture, second));
  ASSERT_NE(first.get(), nullptr);
  ASSERT_NE(second.get(), nullptr);

  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  auto first_result = first_client->async_get_result(first.get());
  auto second_result = second_client->async_get_result(second.get());
  std::vector<std::uint8_t> frame0{kHelperActResult, 0x02u, 0x00u, 0x04u};
  frame0.insert(frame0.end(), packed.begin(), packed.end());
  std::vector<std::uint8_t> frame1{kHelperActResult, 0x03u, 0x01u, 0x04u};
  frame1.insert(frame1.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 7u, frame0);
  fixture.deliver_frame(kHelperActions, 8u, frame1);
  ASSERT_TRUE(spin_until_ready(fixture, first_result));
  ASSERT_TRUE(spin_until_ready(fixture, second_result));
  EXPECT_EQ(first_result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(second_result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

// covers: SES-35, ACT-1, ACT-4, ACT-8
TEST_F(RouterNode, IgnoresStaleActionFrames)
{
  RouterFixture fixture("act_stale", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  bool feedback_seen = false;
  rclcpp_action::Client<tf2_msgs::action::LookupTransform>::SendGoalOptions options;
  options.feedback_callback =
    [&feedback_seen](rclcpp_action::ClientGoalHandle<
      tf2_msgs::action::LookupTransform>::SharedPtr,
    const std::shared_ptr<const tf2_msgs::action::LookupTransform_Feedback> &) {
      feedback_seen = true;
    };
  // Feedback and result before any goal name no live goal either.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActFeedback, 0x00u, 0x00u, 0x09u});
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActResult, 0x00u, 0x00u, 0x04u, 0x09u});
  auto goal_handle = client->async_send_goal(make_spin_goal(), options);
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 4u, {kHelperActGoalResp, 0x01u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x01u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  const auto handle = goal_handle.get();
  ASSERT_NE(handle, nullptr);

  // A duplicate GOAL_RESP, feedback and result for other seqs, and feedback
  // for an unknown action all report nothing to ROS. The rel numbers stay
  // in order so the session applies every frame; the router drops the ones
  // naming no live goal.
  fixture.deliver_frame(kHelperActions, 5u, {kHelperActGoalResp, 0x01u, 0x00u, 0x00u});
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActFeedback, 0x02u, 0x01u, 0x09u});
  fixture.deliver_frame(kHelperActions, 7u, {kHelperActFeedback, 0x03u, 0x07u, 0x09u});
  fixture.deliver_frame(kHelperActions, 8u, {kHelperActResult, 0x02u, 0x01u, 0x04u, 0x09u});
  const auto start = std::chrono::steady_clock::now();
  while (!feedback_seen && std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
  }
  EXPECT_FALSE(feedback_seen) << "stray frames never reach the ROS client";

  // The live goal still completes once its own frames arrive.
  fixture.deliver_frame(kHelperActions, 9u, {kHelperActFeedback, 0x05u, 0x00u});
  auto result_future = client->async_get_result(handle);
  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x03u, 0x00u, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 10u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::SUCCEEDED);

  // Feedback and result after the terminal state name no live goal either.
  fixture.deliver_frame(kHelperActions, 11u, {kHelperActFeedback, 0x00u, 0x00u, 0x09u});
  std::vector<std::uint8_t> late{kHelperActResult, 0x04u, 0x00u, 0x04u};
  late.insert(late.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 12u, late);
  const auto quiet = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - quiet < std::chrono::seconds(2)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
  }
  EXPECT_FALSE(feedback_seen) << "terminal goals take no more feedback";
  EXPECT_EQ(fixture.router().diagnostics().link_state, "connected");
}

// covers: SES-35, ACT-6
TEST_F(RouterNode, AbortsTheGoalOnAnUndecodableResult)
{
  RouterFixture fixture("act_badresult", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  // A result whose payload cannot unpack aborts the goal instead of
  // stranding the ROS client.
  auto result_future = client->async_get_result(goal_handle.get());
  fixture.deliver_frame(kHelperActions, 3u,
    {kHelperActResult, 0x01u, 0x00u, 0x04u, 0xC8u, 0x01u});
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(logged_has(fixture.logged(), "dropped result"));
}

// covers: SES-35
TEST_F(RouterNode, RejectsTheGoalTheMcuNeverAnswers)
{
  RouterFixture fixture("act_timeout", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  // The manual clock jumps past the call timeout: no MCU answer arrives.
  fixture.advance(6000u);
  spin_node(fixture.node());
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  EXPECT_EQ(goal_handle.get(), nullptr) << "an unanswered goal is refused, not stranded";
  EXPECT_TRUE(logged_has(fixture.logged(), "never answered the goal"));
  // A late GOAL_RESP for the forgotten goal applies to nothing.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  const auto quiet = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - quiet < std::chrono::seconds(1)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
  }
}

// covers: SES-35, ACT-5
TEST_F(RouterNode, RejectsTheCancelTheMcuNeverAnswers)
{
  RouterFixture fixture("act_canceltimeout", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  auto cancel = client->async_cancel_goal(goal_handle.get());
  const auto start = std::chrono::steady_clock::now();
  bool cancel_wire = false;
  while (!cancel_wire && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel)
      {
        cancel_wire = true;
      }
    }
  }
  ASSERT_TRUE(cancel_wire);
  // The manual clock jumps past the call timeout: no MCU answer arrives.
  fixture.advance(6000u);
  spin_node(fixture.node());
  ASSERT_TRUE(spin_until_ready(fixture, cancel));
  EXPECT_EQ(cancel.get()->return_code, 1) << "an unanswered cancel reports rejection";
  EXPECT_TRUE(logged_has(fixture.logged(), "never answered the cancel"));
  // A late CANCEL_RESP for the forgotten cancel applies to nothing.
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActCancelResp, 0x01u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x01u});
  const auto quiet = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - quiet < std::chrono::seconds(1)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
  }
}

// covers: SES-35
TEST_F(RouterNode, RejectsCallsWhileTheLinkIsDown)
{
  RouterFixture fixture("act_down", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  // A goal and its cancel go out, then the manual clock jumps past the
  // link timeout: the disconnect aborts both instead of stranding them.
  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  const auto handle = goal_handle.get();
  ASSERT_NE(handle, nullptr);
  auto cancel = client->async_cancel_goal(handle);
  auto result_future = client->async_get_result(handle);
  const auto cancel_start = std::chrono::steady_clock::now();
  bool cancel_wire = false;
  while (!cancel_wire &&
    std::chrono::steady_clock::now() - cancel_start < std::chrono::seconds(10))
  {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel)
      {
        cancel_wire = true;
      }
    }
  }
  ASSERT_TRUE(cancel_wire);

  fixture.advance(3600001u);
  spin_node(fixture.node());
  ASSERT_TRUE(spin_until_ready(fixture, cancel));
  EXPECT_EQ(cancel.get()->return_code, 1) << "the lost cancel reports rejection";
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::ABORTED);

  // A new goal while the link is down is refused at once.
  auto late = client->async_send_goal(make_spin_goal());
  ASSERT_TRUE(spin_until_ready(fixture, late));
  EXPECT_EQ(late.get(), nullptr) << "no ROS goal waits on a dead link";
}

// covers: SES-35
TEST_F(RouterNode, RejectsASecondGoalWhileOneIsPending)
{
  RouterFixture fixture("act_secondpending", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  // The first goal goes out but the MCU never answers it yet.
  auto first = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));

  // A second goal while the first is still pending is rejected at once.
  auto second = client->async_send_goal(make_spin_goal());
  ASSERT_TRUE(spin_until_ready(fixture, second));
  EXPECT_EQ(second.get(), nullptr) << "a pending goal blocks the next one";
  bool second_wire = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
      decoded[2] == kHelperActGoal)
    {
      second_wire = true;
    }
  }
  EXPECT_FALSE(second_wire) << "the rejected goal never reaches the wire";

  // The first goal still completes once the MCU accepts it.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  EXPECT_NE(first.get(), nullptr);
}

// covers: SES-35, ACT-4
TEST_F(RouterNode, IgnoresAGoalResponseForAnotherSeq)
{
  RouterFixture fixture("act_wrongseq", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  // A GOAL_RESP for another seq applies to no pending goal.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x09u, 0x00u});
  for (int i = 0; i < 10; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_FALSE(
    goal_handle.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    << "a wrong-seq response strands nothing, answers nothing";
  // The live goal still completes on its own response.
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActGoalResp, 0x01u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x01u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  EXPECT_NE(goal_handle.get(), nullptr);
}

// covers: SES-35
TEST_F(RouterNode, DropsFeedbackForNoLiveGoal)
{
  RouterFixture fixture("act_badfb", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  bool feedback_seen = false;
  rclcpp_action::Client<tf2_msgs::action::LookupTransform>::SendGoalOptions options;
  options.feedback_callback =
    [&feedback_seen](rclcpp_action::ClientGoalHandle<
      tf2_msgs::action::LookupTransform>::SharedPtr,
    const std::shared_ptr<const tf2_msgs::action::LookupTransform_Feedback> &) {
      feedback_seen = true;
    };
  // Feedback for a seq with no live goal is dropped before parsing: the
  // route exists but nothing is active on it.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActFeedback, 0xFFu, 0x00u});
  for (int i = 0; i < 10; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_FALSE(feedback_seen) << "a bad-seq feedback publishes nothing";

  // With a live goal, feedback for another seq is dropped the same way:
  // the active seq does not match.
  auto goal_handle = client->async_send_goal(make_spin_goal(), options);
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActGoalResp, 0x01u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x01u});
  for (int i = 0; i < 10; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  fixture.deliver_frame(kHelperActions, 4u, {kHelperActFeedback, 0xFFu, 0x00u});
  for (int i = 0; i < 10; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_FALSE(feedback_seen) << "a mismatched-seq feedback publishes nothing";
}

// covers: SES-35
TEST_F(RouterNode, DropsResultForNoLiveGoal)
{
  RouterFixture fixture("act_badres", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  // A result for a seq with no live goal is dropped: the route exists but
  // nothing is active on it.
  std::vector<std::uint8_t> bad_frame{kHelperActResult, 0x00u, 0xFFu, 0x04u};
  bad_frame.insert(bad_frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 2u, bad_frame);
  for (int i = 0; i < 10; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  // The bridge stays connected and the action server still answers.
  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActGoalResp, 0x01u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x01u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  EXPECT_NE(goal_handle.get(), nullptr);
}

// covers: SES-35, REL-2
TEST_F(RouterNode, DropsAnUnackedGoalAfterThreeRetries)
{
  RouterFixture fixture("act_goaldrop", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  // Never ack the GOAL: three 500 ms retries pass, then the frame drops.
  // Each pump frame drives the session poll past the next retry deadline.
  for (int i = 0; i < 4; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(
      kAckTopic, static_cast<std::uint8_t>(i), {kHelperActions, 0x7Fu});
  }
  EXPECT_TRUE(logged_has(fixture.logged(), "no ack for the action frame"))
    << "the unacked GOAL is dropped and counted";
  // A late GOAL_RESP names a seq nothing tracks: it is ignored as stale.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, goal_seq, 0x00u});
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_FALSE(goal_handle.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    << "the dropped goal strands nothing and answers nothing";
}

// covers: SES-35, REL-2
TEST_F(RouterNode, DropsAnUnackedCancelAfterThreeRetries)
{
  RouterFixture fixture("act_canceldrop", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  auto cancel = client->async_cancel_goal(goal_handle.get());
  bool cancel_wire = false;
  const auto start = std::chrono::steady_clock::now();
  while (!cancel_wire && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel)
      {
        cancel_wire = true;
      }
    }
  }
  ASSERT_TRUE(cancel_wire) << "the CANCEL never reached the wire";
  // Never ack the CANCEL: three retries pass, then it drops.
  for (int i = 0; i < 4; ++i) {
    fixture.advance(500u);
    spin_node(fixture.node());
    fixture.deliver_frame(
      kAckTopic, static_cast<std::uint8_t>(i), {kHelperActions, 0x7Fu});
  }
  EXPECT_TRUE(logged_has(fixture.logged(), "no ack for the action frame"))
    << "the unacked CANCEL is dropped and counted";
}

// covers: SES-35
TEST_F(RouterNode, DropsActionFramesBeforeHandshake)
{
  RouterFixture fixture("act_early", remapped(), RouterParams{},
    512u, true, action_session_config());
  // An action frame before HELLO is dropped: the session is not handshaking.
  fixture.deliver_frame(kHelperActions, 0u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  // The handshake still completes after the early frame.
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  EXPECT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
}

// covers: SES-35
TEST_F(RouterNode, RejectsTheCancelOfATerminalGoal)
{
  RouterFixture fixture("act_termcancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  const auto handle = goal_handle.get();
  ASSERT_NE(handle, nullptr);

  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, 0x00u, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 4u, frame);

  // Canceling a terminal goal reports it instead of touching the wire. The
  // cancel goes out before the client first spins on the result, so the
  // client still holds the handle while the bridge already stored it.
  auto cancel = client->async_cancel_goal(handle);
  ASSERT_TRUE(spin_until_ready(fixture, cancel));
  EXPECT_EQ(cancel.get()->return_code, 3) << "a terminal goal reports its end";
  auto result_future = client->async_get_result(handle);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  bool cancel_wire = false;
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(500)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel)
      {
        cancel_wire = true;
      }
    }
  }
  EXPECT_FALSE(cancel_wire) << "no CANCEL goes out for a terminal goal";
}

// covers: SES-35
TEST_F(RouterNode, ResyncsIdleRoutes)
{
  RouterFixture fixture("act_idle", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  // No goal ever runs here: the re-handshake syncs routes with no active
  // goal to abort and no status to publish.
  fixture.script_frame(kHelperControl, 5u, helper_hello(0x4445u, 1u, 512u, 0xCCu));
  fixture.script_frame(kHelperControl, 6u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.script_frame(kParamsTopic, 1u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.script_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.script_frame(kHelperActions, 5u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.script_frame(kHelperActions, 6u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
  fixture.router().poll();
  EXPECT_EQ(fixture.router().diagnostics().link_state, "connected")
    << "the re-handshake completes with no goals around";
}

// covers: SES-35, ACT-6
TEST_F(RouterNode, CompletesTheGoalOnAnAbortedOutcome)
{
  RouterFixture fixture("act_abortresult", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);
  auto result_future = client->async_get_result(goal_handle.get());

  // The MCU aborts the goal itself: the terminal outcome completes the ROS
  // goal as aborted.
  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, 0x00u, 0x06u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 3u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::ABORTED);
}

// covers: SES-35
TEST_F(RouterNode, AbortsThePendingGoalOnDisconnect)
{
  RouterFixture fixture("act_pendabort", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  // The goal goes out but the MCU never answers it; the link dies first.
  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.advance(3600001u);
  spin_node(fixture.node());
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  EXPECT_EQ(goal_handle.get(), nullptr) << "a pending goal is refused on disconnect";
}

// covers: SES-35, ACT-5
TEST_F(RouterNode, RefusesTheCancelTheMcuRefuses)
{
  RouterFixture fixture("act_cancelrefuse", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  auto cancel = client->async_cancel_goal(goal_handle.get());
  const auto start = std::chrono::steady_clock::now();
  bool cancel_wire = false;
  while (!cancel_wire && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel)
      {
        cancel_wire = true;
      }
    }
  }
  ASSERT_TRUE(cancel_wire) << "the CANCEL never reached the wire";
  // The MCU refuses the cancel: the ROS cancel reports the refusal and the
  // goal stays live.
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActCancelResp, 0x01u, 0x00u, 0x01u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x01u});
  ASSERT_TRUE(spin_until_ready(fixture, cancel));
  EXPECT_EQ(cancel.get()->return_code, 1) << "a refused cancel reports rejection";

  // The refused cancel leaves the goal live: its result still completes it.
  auto result_future = client->async_get_result(goal_handle.get());
  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x02u, 0x00u, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 4u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

// covers: SES-35, ACT-3
TEST_F(RouterNode, AbortsTheGoalOnAnUndecodableFeedback)
{
  RouterFixture fixture("act_badfeedback", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  bool feedback_seen = false;
  rclcpp_action::Client<tf2_msgs::action::LookupTransform>::SendGoalOptions options;
  options.feedback_callback =
    [&feedback_seen](rclcpp_action::ClientGoalHandle<
      tf2_msgs::action::LookupTransform>::SharedPtr,
    const std::shared_ptr<const tf2_msgs::action::LookupTransform_Feedback> &) {
      feedback_seen = true;
    };
  auto goal_handle = client->async_send_goal(make_spin_goal(), options);
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  // Feedback that cannot unpack is dropped and never reaches ROS: the
  // frame carries no rel_seq, only the goal seq, the index and the payload.
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActFeedback, 0x00u, 0x00u, 0xC8u});
  const auto start = std::chrono::steady_clock::now();
  while (!feedback_seen && std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
  }
  EXPECT_FALSE(feedback_seen) << "undecodable feedback never reaches the ROS client";
  EXPECT_TRUE(logged_has(fixture.logged(), "dropped feedback"));

  // The live goal still completes once its own result arrives.
  auto result_future = client->async_get_result(goal_handle.get());
  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, 0x00u, 0x04u};
  frame.insert(frame.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 4u, frame);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

// covers: SES-35
TEST_F(RouterNode, QuietObservationKeepsTheLinkConnected)
{
  // A short link timeout makes the hazard deterministic: a wall wait that
  // only watches for ROS delivery must not spend the link's fake-time
  // budget, or a fast machine burns past the timeout and drops a live link.
  SessionConfig config = action_session_config();
  config.link_timeout_ms = 1000;
  RouterFixture fixture("act_quiet", remapped(), RouterParams{},
    512u, true, config);
  handshake_with_actions(fixture);
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(500)) {
    fixture.poll_holding_clock();
    spin_node(fixture.node());
  }
  EXPECT_EQ(fixture.router().diagnostics().link_state, "connected")
    << "a quiet wait leaves a live link alone";
}

// covers: SES-35
TEST_F(RouterNode, PublishesTheAbortedStatusOnResync)
{
  RouterFixture fixture("act_resync", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);
  auto result_future = client->async_get_result(goal_handle.get());

  std::vector<action_msgs::msg::GoalStatusArray> statuses;
  auto sub = fixture.node()->create_subscription<action_msgs::msg::GoalStatusArray>(
    "spin/_action/status", 10,
    [&statuses](action_msgs::msg::GoalStatusArray::SharedPtr msg) {
      statuses.push_back(*msg);
    });

  // Queue the whole re-handshake without polling: the abort and the
  // re-handshake land in one router poll, so the sync itself publishes the
  // aborted status before any periodic publish can clear it.
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.script_frame(kHelperControl, 5u, helper_hello(0x4445u, 1u, 512u, 0xCCu));
  fixture.script_frame(kHelperControl, 6u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.script_frame(kParamsTopic, 1u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.script_frame(kServicesTopic, 1u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  fixture.script_frame(kHelperActions, 5u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.script_frame(kHelperActions, 6u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
  fixture.router().poll();
  spin_node(fixture.node());
  EXPECT_EQ(fixture.router().diagnostics().link_state, "connected")
    << "the re-handshake completed in one poll";
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::ABORTED);
  bool aborted_seen = false;
  for (const auto & status : statuses) {
    for (const auto & entry : status.status_list) {
      if (entry.status == action_msgs::msg::GoalStatus::STATUS_ABORTED) {
        aborted_seen = true;
      }
    }
  }
  EXPECT_TRUE(aborted_seen) << "the sync published the aborted goal status";
}

// covers: SES-35
TEST_F(RouterNode, PipelinesAGoalBehindAnUnackedOne)
{
  RouterFixture fixture("act_pipe", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_two_actions(fixture);
  auto first_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  auto second_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin2");
  ASSERT_TRUE(first_client->wait_for_action_server(std::chrono::seconds(10)));
  ASSERT_TRUE(second_client->wait_for_action_server(std::chrono::seconds(10)));

  // The first goal goes out unacked; the second goal queues behind it and
  // takes the next free wire seq instead of clashing with the live one.
  auto first = first_client->async_send_goal(make_spin_goal());
  std::uint8_t first_index = 0xFFu;
  std::uint8_t first_seq = 0xFFu;
  ASSERT_TRUE(wait_for_indexed_goal(fixture, first_index, first_seq));
  auto second = second_client->async_send_goal(make_spin_goal());
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x00u});
  std::uint8_t second_index = 0xFFu;
  std::uint8_t second_seq = 0xFFu;
  const auto start = std::chrono::steady_clock::now();
  while (second_index != 0x01u &&
    std::chrono::steady_clock::now() - start < std::chrono::seconds(10))
  {
    if (!wait_for_indexed_goal(fixture, second_index, second_seq)) {
      break;
    }
  }
  EXPECT_EQ(second_index, 0x01u) << "the second action walks its own wire index";
  EXPECT_EQ(second_seq, 0x01u) << "the bridge skips seqs live on other actions";
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x01u});
  fixture.deliver_frame(kHelperActions, 5u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActGoalResp, 0x01u, 0x01u, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  ASSERT_TRUE(spin_until_ready(fixture, second));
  EXPECT_NE(first.get(), nullptr);
  EXPECT_NE(second.get(), nullptr);
}

// covers: SES-35
TEST_F(RouterNode, AnswersTheSecondRouteWhileTheFirstStillPends)
{
  RouterFixture fixture("act_secondfirst", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_two_actions(fixture);
  auto first_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  auto second_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin2");
  ASSERT_TRUE(first_client->wait_for_action_server(std::chrono::seconds(10)));
  ASSERT_TRUE(second_client->wait_for_action_server(std::chrono::seconds(10)));

  // Both goals go out and stay pending: the bridge skips seqs live on the
  // other action, so the two wire seqs differ.
  auto first = first_client->async_send_goal(make_spin_goal());
  std::uint8_t first_index = 0xFFu;
  std::uint8_t first_seq = 0xFFu;
  ASSERT_TRUE(wait_for_indexed_goal(fixture, first_index, first_seq));
  auto second = second_client->async_send_goal(make_spin_goal());
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x00u});
  std::uint8_t second_index = 0xFFu;
  std::uint8_t second_seq = 0xFFu;
  const auto start = std::chrono::steady_clock::now();
  while (second_index != 0x01u &&
    std::chrono::steady_clock::now() - start < std::chrono::seconds(10))
  {
    if (!wait_for_indexed_goal(fixture, second_index, second_seq)) {
      break;
    }
  }
  ASSERT_EQ(second_index, 0x01u);
  ASSERT_NE(first_seq, second_seq);

  // The MCU answers the second route first: the router walks past the first
  // route's pending goal to reach the second one.
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x01u});
  fixture.deliver_frame(kHelperActions, 5u, {kHelperActGoalResp, 0x00u, second_seq, 0x00u});
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActGoalResp, 0x01u, first_seq, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  ASSERT_TRUE(spin_until_ready(fixture, second));
  EXPECT_NE(first.get(), nullptr);
  EXPECT_NE(second.get(), nullptr);
}

// covers: SES-35
TEST_F(RouterNode, AcceptsAGoalWhileAnotherActionRuns)
{
  RouterFixture fixture("act_tworun", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_two_actions(fixture);
  auto first_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  auto second_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin2");
  ASSERT_TRUE(first_client->wait_for_action_server(std::chrono::seconds(10)));
  ASSERT_TRUE(second_client->wait_for_action_server(std::chrono::seconds(10)));

  // Accept the first goal, then start the second: the bridge skips the live
  // wire seq of the other action instead of clashing with it.
  auto first = first_client->async_send_goal(make_spin_goal());
  std::uint8_t first_index = 0xFFu;
  std::uint8_t first_seq = 0xFFu;
  ASSERT_TRUE(wait_for_indexed_goal(fixture, first_index, first_seq));
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x00u});
  fixture.deliver_frame(kHelperActions, 4u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  ASSERT_NE(first.get(), nullptr);
  auto second = second_client->async_send_goal(make_spin_goal());
  std::uint8_t second_index = 0xFFu;
  std::uint8_t second_seq = 0xFFu;
  const auto start = std::chrono::steady_clock::now();
  while (second_index != 0x01u &&
    std::chrono::steady_clock::now() - start < std::chrono::seconds(10))
  {
    if (!wait_for_indexed_goal(fixture, second_index, second_seq)) {
      break;
    }
  }
  EXPECT_EQ(second_index, 0x01u);
  EXPECT_EQ(second_seq, 0x01u) << "the bridge skips the live seq of the other action";
  fixture.deliver_frame(kAckTopic, 5u, {kHelperActions, 0x01u});
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActGoalResp, 0x01u, 0x01u, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, second));
  EXPECT_NE(second.get(), nullptr);
}

// covers: SES-35
TEST_F(RouterNode, AcceptsAGoalWhileAnotherIsActive)
{
  RouterFixture fixture("act_tworun", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_two_actions(fixture);
  auto first_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  auto second_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin2");
  ASSERT_TRUE(first_client->wait_for_action_server(std::chrono::seconds(10)));
  ASSERT_TRUE(second_client->wait_for_action_server(std::chrono::seconds(10)));

  // Accept the first goal, then start the second: the bridge skips the live
  // wire seq of the other action instead of clashing with it.
  auto first = first_client->async_send_goal(make_spin_goal());
  std::uint8_t first_index = 0xFFu;
  std::uint8_t first_seq = 0xFFu;
  ASSERT_TRUE(wait_for_indexed_goal(fixture, first_index, first_seq));
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x00u});
  fixture.deliver_frame(kHelperActions, 5u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  ASSERT_NE(first.get(), nullptr);
  auto second = second_client->async_send_goal(make_spin_goal());
  std::uint8_t second_index = 0xFFu;
  std::uint8_t second_seq = 0xFFu;
  const auto start = std::chrono::steady_clock::now();
  while (second_index != 0x01u &&
    std::chrono::steady_clock::now() - start < std::chrono::seconds(10))
  {
    if (!wait_for_indexed_goal(fixture, second_index, second_seq)) {
      break;
    }
  }
  EXPECT_EQ(second_index, 0x01u);
  EXPECT_EQ(second_seq, 0x01u) << "the bridge skips the live seq of the other action";
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x01u});
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActGoalResp, 0x01u, 0x01u, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, second));
  EXPECT_NE(second.get(), nullptr);
}

// covers: SES-35, ACT-5
TEST_F(RouterNode, CancelsOneOfTwoLiveGoals)
{
  RouterFixture fixture("act_two_cancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_two_actions(fixture);
  auto first_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  auto second_client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin2");
  ASSERT_TRUE(first_client->wait_for_action_server(std::chrono::seconds(10)));
  ASSERT_TRUE(second_client->wait_for_action_server(std::chrono::seconds(10)));

  auto first = first_client->async_send_goal(make_spin_goal());
  std::uint8_t first_index = 0xFFu;
  std::uint8_t first_seq = 0xFFu;
  ASSERT_TRUE(wait_for_indexed_goal(fixture, first_index, first_seq));
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x00u});
  auto second = second_client->async_send_goal(make_spin_goal());
  std::uint8_t second_index = 0xFFu;
  std::uint8_t second_seq = 0xFFu;
  ASSERT_TRUE(wait_for_indexed_goal(fixture, second_index, second_seq));
  fixture.deliver_frame(kAckTopic, 4u, {kHelperActions, 0x01u});
  fixture.deliver_frame(kHelperActions, 5u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kHelperActions, 6u, {kHelperActGoalResp, 0x01u, 0x01u, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, first));
  ASSERT_TRUE(spin_until_ready(fixture, second));
  ASSERT_NE(first.get(), nullptr);
  ASSERT_NE(second.get(), nullptr);

  // Canceling the second goal answers on its own route; the first route
  // comes first in the map and sees a cancel response for no pending
  // cancel, so it moves on.
  auto cancel = second_client->async_cancel_goal(second.get());
  const auto start = std::chrono::steady_clock::now();
  bool cancel_wire = false;
  while (!cancel_wire && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    fixture.advance(20u);
    spin_node(fixture.node());
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
        decoded[2] == kHelperActCancel && decoded[4] == 0x01u)
      {
        cancel_wire = true;
      }
    }
  }
  ASSERT_TRUE(cancel_wire) << "the CANCEL never reached the wire";
  fixture.deliver_frame(kHelperActions, 7u, {kHelperActCancelResp, 0x02u, 0x01u, 0x00u});
  fixture.deliver_frame(kAckTopic, 7u, {kHelperActions, 0x02u});
  ASSERT_TRUE(spin_until_ready(fixture, cancel));
  EXPECT_EQ(cancel.get()->return_code, 0) << "the MCU accepted the cancel";
}

// covers: SES-35, ACT-5
TEST_F(RouterNode, RefusesTheCancelTheLinkRefuses)
{
  RouterFixture fixture("act_downcancel", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);

  // The cancel goes out just as the link dies: the take still sees the live
  // goal, but the session refuses the CANCEL, so the ROS cancel is rejected
  // instead of queuing behind the dead link.
  auto cancel = client->async_cancel_goal(goal_handle.get());
  fixture.advance(3600001u);
  spin_node(fixture.node());
  ASSERT_TRUE(spin_until_ready(fixture, cancel));
  EXPECT_EQ(cancel.get()->return_code, 1) << "a cancel on a dead link reports rejection";
  EXPECT_TRUE(logged_has(fixture.logged(), "the link refused the ROS cancel"));
}

// covers: SES-35, ACT-3
TEST_F(RouterNode, DropsTheGoalThatDoesNotPack)
{
  RouterFixture fixture("act_badgoal", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));

  // A frame name past the wire length passes the middleware but never
  // packs, so the take drops the goal straight away.
  auto big = make_spin_goal();
  big.target_frame = std::string(70000u, 'f');
  auto goal_handle = client->async_send_goal(big);
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  EXPECT_EQ(goal_handle.get(), nullptr) << "an unpackable goal is refused, not stranded";
  EXPECT_TRUE(logged_has(fixture.logged(), "dropped ROS goal"));
  bool goal_wire = false;
  for (const auto & unit : fixture.drain()) {
    const auto decoded = fixture.checked_decode(unit);
    if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
      decoded[2] == kHelperActGoal)
    {
      goal_wire = true;
    }
  }
  EXPECT_FALSE(goal_wire) << "the unpackable goal never reaches the wire";
}

// covers: SES-35
TEST_F(RouterNode, DropsALateActionDeclare)
{
  RouterFixture fixture("act_latedeclare", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
  // A DECLARE after the handshake is stale: the walk already finished, so
  // the session drops it and the action server stays up.
  const std::array<std::uint8_t, 8> stale_hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 2u,
    helper_action_declare(0u, stale_hash.data(), "tf2_msgs/action/LookupTransform", "spin2"));
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_TRUE(client->wait_for_action_server(std::chrono::milliseconds(200)))
      << "the action server survives a stale declare";
  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> payload;
  EXPECT_TRUE(wait_for_wire_goal(fixture, goal_seq, payload))
      << "goals still flow after the stale declare";
}

// covers: SES-35
TEST_F(RouterNode, DropsAGoalResponseWithABadDecision)
{
  RouterFixture fixture("act_baddecision", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> wire;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, wire));
  // A decision byte outside the protocol is not a response: dropped.
  // The dropped frame does not advance the rel sequence.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0xFFu});
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_FALSE(goal_handle.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
      << "a bad decision answers nothing";
  // The live goal still completes on a good response.
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 3u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  EXPECT_NE(goal_handle.get(), nullptr);
}

// covers: SES-35
TEST_F(RouterNode, DropsAResultWithABadOutcome)
{
  RouterFixture fixture("act_badresult", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
  auto goal_handle = client->async_send_goal(make_spin_goal());
  std::uint8_t goal_seq = 0xFFu;
  std::vector<std::uint8_t> wire;
  ASSERT_TRUE(wait_for_wire_goal(fixture, goal_seq, wire));
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x00u});
  ASSERT_TRUE(spin_until_ready(fixture, goal_handle));
  ASSERT_NE(goal_handle.get(), nullptr);
  // An outcome byte outside the protocol is not a result: dropped.
  Converter converter;
  tf2_msgs::action::LookupTransform_Result result;
  const auto packed = pack_action(
    "tf2_msgs/action/LookupTransform_Result", &result, converter);
  std::vector<std::uint8_t> bad{kHelperActResult, 0x00u, 0x00u, 0xFFu};
  bad.insert(bad.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 3u, bad);
  auto result_future = client->async_get_result(goal_handle.get());
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  EXPECT_FALSE(result_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
      << "a bad outcome completes nothing";
  // The live goal still completes on a good result.
  // The dropped bad frame was refused before its rel was checked.
  std::vector<std::uint8_t> good{kHelperActResult, 0x01u, 0x00u, 0x04u};
  good.insert(good.end(), packed.begin(), packed.end());
  fixture.deliver_frame(kHelperActions, 4u, good);
  ASSERT_TRUE(spin_until_ready(fixture, result_future));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

// covers: SES-35
TEST_F(RouterNode, DropsASpuriousActionAck)
{
  RouterFixture fixture("act_badack", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  // An ack with nothing outstanding names no live frame: dropped, and the
  // link stays up for real traffic afterwards.
  fixture.deliver_frame(kAckTopic, 2u, {kHelperActions, 0x7Fu});
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  EXPECT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)))
      << "the bridge survives a spurious ack";
}

TEST_F(RouterNode, DropsMalformedActionFrames)
{
  RouterFixture fixture("act_malformed", remapped(), RouterParams{},
    512u, true, action_session_config());
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
  // Short frames are dropped by length before any field is read: a
  // GOAL_RESP without a decision and a RESULT without an outcome.
  fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u});
  fixture.deliver_frame(kHelperActions, 3u, {kHelperActResult, 0x01u, 0x00u});
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  // A wrong-index DECLARE during the next handshake is dropped: the
  // session is already past the actions walk.
  EXPECT_TRUE(client->wait_for_action_server(std::chrono::milliseconds(200)))
      << "the bridge survives malformed action frames";
}

TEST_F(RouterNode, DropsAWrongIndexDeclareDuringTheWalk)
{
  RouterFixture fixture("act_badindex", remapped(), RouterParams{},
    512u, true, action_session_config());
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  // A DECLARE before the walk reaches actions arrives while no action is
  // awaited: dropped without touching the walk state.
  const std::array<std::uint8_t, 8> early_hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, early_hash.data(), "tf2_msgs/action/LookupTransform", "early"));
  fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
  fixture.deliver_frame(kHelperServices, 0u,
    std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
  // A truncated DECLARE mid-walk is dropped by length before any field is
  // read; a DECLARE for the wrong index is dropped by index check.
  fixture.deliver_frame(kHelperActions, 1u, std::vector<std::uint8_t>{kHelperActDeclare});
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperActions, 2u,
    helper_action_declare(5u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  // The walk completes on the correctly indexed DECLARE.
  fixture.deliver_frame(kHelperActions, 1u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
  fixture.deliver_frame(kHelperActions, 2u,
    std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x01u, 0x01u});
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  EXPECT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)))
      << "the bridge recovers from a wrong-index declare";
}

TEST_F(RouterNode, DropsAnEarlyDeclareBeforeTheActionsWalk)
{
  RouterFixture fixture("act_earlydeclare", remapped(), RouterParams{},
    512u, true, action_session_config());
  // A DECLARE before the walk reaches actions arrives while nothing is
  // awaited: dropped, and the walk still completes afterwards.
  const std::array<std::uint8_t, 8> hash =
    installed_action_hash("tf2_msgs/action/LookupTransform");
  fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
  fixture.advance_past_boot_wait();
  fixture.deliver_frame(kHelperControl, 1u,
    helper_topic(0u, kBattery, 0x00u, installed_hash("std_msgs/msg/Float32").data(),
      "std_msgs/msg/Float32", "battery"));
  fixture.deliver_frame(kHelperActions, 0u,
    helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "early"));
  for (int i = 0; i < 5; ++i) {
    fixture.advance(20u);
    spin_node(fixture.node());
  }
  handshake_with_actions(fixture);
  auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
    fixture.node(), "spin");
  EXPECT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)))
      << "the bridge recovers from an early declare";
}

// The router reports the earliest of its session, pacer, repairs and call
// timeouts, so the bridge arms one one-shot timer for the earliest instead
// of sampling on a period.
// covers: SES-27
TEST_F(RouterNode, DeadlineWhenIdleIsTheHeartbeat)
{
    RouterFixture fixture("dl_idle", remapped(), RouterParams{});
    fixture.handshake();
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(3000));
}

// An idle link wakes for its heartbeats and nothing else: driving the
// clock from deadline to deadline covers ten seconds in exactly twenty
// polls, and no deadline ever reaches past the next beat or the ceiling.
TEST_F(RouterNode, IdleWakesMatchTheDueWork)
{
    RouterFixture fixture("dl_idlewakes", remapped(), RouterParams{},
      512u, true, action_session_config());
    fixture.handshake();
    // The handshake completes at the boot wait's expiry, so the idle walk
    // starts there instead of at zero.
    std::chrono::nanoseconds now{std::chrono::milliseconds(SessionConfig().boot_wait_ms)};
    int wakes = 0;
    for (int i = 0; i < 20; ++i) {
      const auto deadline = fixture.router().next_deadline();
      ASSERT_TRUE(deadline.has_value());
      ASSERT_LE(*deadline - now, std::chrono::milliseconds(500));
      const auto step = std::chrono::duration_cast<std::chrono::milliseconds>(*deadline - now);
      fixture.advance(static_cast<std::uint32_t>(step.count()));
      now = *deadline;
      ++wakes;
    }
    EXPECT_EQ(wakes, 20);
    EXPECT_EQ(
      now, std::chrono::seconds(10) + std::chrono::milliseconds(SessionConfig().boot_wait_ms));
}

// covers: SES-27
TEST_F(RouterNode, HeartbeatIsServedOnItsDeadline)
{
    RouterFixture fixture("dl_hb", remapped(), RouterParams{});
    fixture.handshake();
    fixture.drain();
    fixture.advance(499);
    EXPECT_TRUE(fixture.drain().empty());
    fixture.advance(1);
    EXPECT_EQ(fixture.drain().size(), 1u) << "the heartbeat leaves on its deadline";
}

// covers: SES-27
TEST_F(RouterNode, PacerReportsTheNextPermit)
{
    RouterParams params;
    params.rate_limits = {{"cmd_vel", 4.0}};
    RouterFixture fixture("dl_pacer", remapped(), params);
    fixture.handshake();
    auto pub = fixture.node()->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    geometry_msgs::msg::Twist first;
    first.linear.x = 1.0;
    pub->publish(first);
    // The publisher matches the subscription while the test spins: a first
    // publish lost to discovery would leave the pacer empty for the wrong
    // reason, so the test spins until the frame is out.
    bool framed = false;
    for (int i = 0; i < 10 && !framed; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      framed = !fixture.drain().empty();
    }
    ASSERT_TRUE(framed) << "the first frame leaves at once";
    geometry_msgs::msg::Twist second;
    second.linear.x = 2.0;
    pub->publish(second);
    spin_node(fixture.node());
    fixture.router().transmit();
    EXPECT_TRUE(fixture.drain().empty()) << "the second frame waits for its permit";
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(2750)) << "the pacer beats the heartbeat";
    fixture.advance(250);
    const auto units = fixture.drain();
    ASSERT_EQ(units.size(), 1u) << "the second frame leaves on its permit, with no heartbeat";
    EXPECT_EQ(fixture.checked_decode(units[0])[0], kCmdVel);
    const auto idle = fixture.router().next_deadline();
    ASSERT_TRUE(idle.has_value());
    EXPECT_EQ(*idle, std::chrono::milliseconds(3000));
}

// The verdict checks the type, never the name, so a service with an
// uncreatable name still resolves: the handshake reports it ok while no
// route serves it, and the repair retries it on its spacing.
void handshake_with_uncreatable_service(RouterFixture & fixture)
{
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(
        kServicesTopic, 0u, helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger",
        "reset"));
    fixture.deliver_frame(
        kServicesTopic, 1u, helper_service_declare(1u, 0x01u, hash.data(), "std_srvs/srv/Trigger",
        "trigger"));
    fixture.deliver_frame(
        kServicesTopic, 2u, helper_service_declare(2u, 0x00u, hash.data(), "std_srvs/srv/Trigger",
        "not a service"));
    fixture.deliver_frame(
        kServicesTopic, 3u, helper_service_declare(3u, 0x00u, float_hash.data(),
        "std_srvs/srv/Trigger", "refused"));
    fixture.deliver_frame(
        kServicesTopic, 4u, std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x04u, 0x01u});
    fixture.drain();
}

// A refused topic names no repair: the verdict is hash mismatch, so only
// the heartbeat arms the timer.
TEST_F(RouterNode, RefusedTopicSetsNoRepair)
{
    RouterFixture fixture("dl_refused", remapped(), RouterParams{});
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> twist_hash = installed_hash("geometry_msgs/msg/Twist");
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 2u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.expect_topic_req(1u);
    fixture.deliver_frame(
        kHelperControl, 2u,
        helper_topic(1u, kEchoVel, 0x00u, twist_hash.data(), "std_msgs/msg/Float32", "charge"));
    fixture.drain();
    ASSERT_EQ(fixture.router().diagnostics().link_state, "connected");
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(3000));
}

TEST_F(RouterNode, MissingRouteRepairIsServedOnItsDeadline)
{
    RouterFixture fixture("dl_repair", remapped(), RouterParams{});
    fixture.handshake();
    handshake_with_budget_overflow(fixture, 61);
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(100));
    fixture.advance(999);
    EXPECT_EQ(fixture.router().publisher_count(), 60u) << "no repair before the refill";
    fixture.advance(1000);
    EXPECT_EQ(fixture.router().publisher_count(), 61u) << "the repair runs on the refill";
}

// An action walk with a valid, an invalid and a hash-mismatched name:
// the verdicts are ok, conflict and mismatch in order.
void handshake_with_uncreatable_action(RouterFixture & fixture)
{
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    fixture.advance_past_boot_wait();
    fixture.deliver_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    fixture.deliver_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(
        kServicesTopic, 0u, std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    fixture.deliver_frame(
        kHelperActions, 0u,
        helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
    fixture.deliver_frame(
        kHelperActions, 1u,
        helper_action_declare(
          1u, hash.data(), "tf2_msgs/action/LookupTransform", "not an action"));
    fixture.deliver_frame(
        kHelperActions, 2u,
        helper_action_declare(
          2u, float_hash.data(), "tf2_msgs/action/LookupTransform", "refused"));
    fixture.deliver_frame(
        kHelperActions, 3u, std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x03u, 0x01u});
    fixture.drain();
}

// The handshake can also complete on the receive path, before any poll
// runs the repairs: the deadline still names the missing route, whose
// repair has no record yet.
TEST_F(RouterNode, ReceivePathReportsRepairBeforeFirstPoll)
{
  // Without node interfaces no service endpoint can be created, so the
  // handshake reports the service ok while no route serves it.
    RouterFixture fixture("dl_recv", remapped(), RouterParams{}, 512u, true, SessionConfig(),
      true, false);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> hash = installed_service_hash("std_srvs/srv/Trigger");
    fixture.script_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0x4Cu));
    EXPECT_TRUE(fixture.router().receive());
    fixture.advance_past_boot_wait();
    fixture.script_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kServicesTopic, 0u,
        helper_service_declare(0u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "reset"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kServicesTopic, 1u,
        helper_service_declare(1u, 0x00u, hash.data(), "std_srvs/srv/Trigger", "spare"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kServicesTopic, 2u, std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x02u, 0x01u});
    EXPECT_TRUE(fixture.router().receive());
    ASSERT_EQ(fixture.router().diagnostics().link_state, "connected");
    // No poll ran yet, so the repair has no record: the deadline still
    // names it through the missing entry.
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(100));
}

TEST_F(RouterNode, MissingServiceRepairIsServedOnItsDeadline)
{
  // Without node interfaces no service endpoint can be created, so the
  // handshake reports the service ok while no route serves it.
    RouterFixture fixture("dl_svcrepair", remapped(), RouterParams{}, 512u, true, SessionConfig(),
      true, false);
    handshake_with_uncreatable_service(fixture);
    ASSERT_EQ(fixture.router().diagnostics().link_state, "connected")
        << "the walk terminates around the missing service";
    const auto count_named = [&fixture]() {
      return std::count_if(
            fixture.logged().begin(), fixture.logged().end(),
        [](const std::string & line) {
              return line.find("trigger") != std::string::npos;
            });
    };
    const auto missed_before = count_named();
    EXPECT_GE(missed_before, 1u) << "the handshake logs the missing service";
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(2600));
    fixture.advance(99);
    EXPECT_EQ(count_named(), missed_before) << "no repair before the spacing";
    fixture.advance(1);
    EXPECT_GT(count_named(), missed_before) << "the repair runs on its deadline";
}

// The action walk completes on the receive path too, before any poll
// runs the repairs: the deadline still names the missing action, whose
// repair has no record yet.
TEST_F(RouterNode, ReceivePathReportsActionRepairBeforeFirstPoll)
{
  // Without node interfaces no action endpoint can be created, so the
  // handshake reports the action ok while no route serves it.
    RouterFixture fixture("dl_recvact", remapped(), RouterParams{}, 512u, true, SessionConfig(),
      true, false);
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    const std::array<std::uint8_t, 8> hash =
      installed_action_hash("tf2_msgs/action/LookupTransform");
    fixture.script_frame(kHelperControl, 0u, helper_hello(0x4444u, 1u, 512u, 0xCCu));
    EXPECT_TRUE(fixture.router().receive());
    fixture.advance_past_boot_wait();
    fixture.script_frame(
        kHelperControl, 1u,
        helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", "battery"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(kParamsTopic, 0u, std::vector<std::uint8_t>{0x04u, 0x00u, 0x00u, 0x01u});
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kServicesTopic, 0u, std::vector<std::uint8_t>{kHelperSvcStatus, 0x00u, 0x00u, 0x01u});
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kHelperActions, 0u,
        helper_action_declare(0u, hash.data(), "tf2_msgs/action/LookupTransform", "spin"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kHelperActions, 1u,
        helper_action_declare(
          1u, hash.data(), "tf2_msgs/action/LookupTransform", "not an action"));
    EXPECT_TRUE(fixture.router().receive());
    fixture.script_frame(
        kHelperActions, 2u, std::vector<std::uint8_t>{kHelperActStatus, 0x00u, 0x02u, 0x01u});
    EXPECT_TRUE(fixture.router().receive());
    ASSERT_EQ(fixture.router().diagnostics().link_state, "connected");
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(100));
}

TEST_F(RouterNode, MissingActionRepairIsServedOnItsDeadline)
{
  // Without node interfaces no action endpoint can be created, so the
  // handshake reports the action ok while no route serves it.
    RouterFixture fixture("dl_actrepair", remapped(), RouterParams{}, 512u, true,
      action_session_config(), true, false);
    handshake_with_uncreatable_action(fixture);
    ASSERT_EQ(fixture.router().diagnostics().link_state, "connected")
        << "the walk terminates around the missing action";
    const auto count_named = [&fixture]() {
      return std::count_if(
            fixture.logged().begin(), fixture.logged().end(),
        [](const std::string & line) {
              return line.find("spin") != std::string::npos;
            });
    };
    const auto missed_before = count_named();
    EXPECT_GE(missed_before, 1u) << "the handshake logs the missing action";
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(2600));
    fixture.advance(99);
    EXPECT_EQ(count_named(), missed_before) << "no repair before the spacing";
    fixture.advance(1);
    EXPECT_GT(count_named(), missed_before) << "the repair runs on its deadline";
}

// An accepted goal republishes its status array every second while it is
// active: the bridge wakes for the period, not for the ceiling.
TEST_F(RouterNode, ActiveGoalStatusIsServedOnItsDeadline)
{
    RouterFixture fixture("dl_actstatus", remapped(), RouterParams{},
      512u, true, action_session_config());
    handshake_with_actions(fixture);
    fixture.advance(250);
    auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
        fixture.node(), "spin");
    ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
    static_cast<void>(client->async_send_goal(make_spin_goal()));
    bool sent = false;
    for (int i = 0; i < 10 && !sent; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      for (const auto & unit : fixture.drain()) {
        const auto decoded = fixture.checked_decode(unit);
        if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
          decoded[2] == kHelperActGoal)
        {
          sent = true;
        }
      }
    }
    ASSERT_TRUE(sent) << "the GOAL reaches the wire";
    std::vector<action_msgs::msg::GoalStatusArray> statuses;
    auto status_sub = fixture.node()->create_subscription<action_msgs::msg::GoalStatusArray>(
        "spin/_action/status", 10,
        [&statuses](action_msgs::msg::GoalStatusArray::SharedPtr message) {
          statuses.push_back(*message);
        });
    // The MCU accepts goal 0 and acks the host GOAL; the clock stays at 250.
    fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
    fixture.deliver_frame(kAckTopic, 0u, {kHelperActions, 0x00u});
    static_cast<void>(status_sub);
    for (int i = 0; i < 10; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
    }
    const auto executing = [&statuses]() {
      return std::any_of(statuses.begin(), statuses.end(), [](const auto & array) {
        return std::any_of(
                array.status_list.begin(), array.status_list.end(),
                [](const auto & entry) {return entry.status == 2;});
      });
    };
    ASSERT_TRUE(executing()) << "the accept publishes the executing status";
    fixture.advance(250);
    const auto at_half = fixture.router().next_deadline();
    ASSERT_TRUE(at_half.has_value());
    EXPECT_EQ(*at_half, std::chrono::milliseconds(3500));
    fixture.advance(500);
    const auto due = fixture.router().next_deadline();
    ASSERT_TRUE(due.has_value());
    EXPECT_EQ(*due, std::chrono::milliseconds(3750))
        << "the status period beats the heartbeat";
    const std::size_t seen = statuses.size();
    fixture.advance(250);
    spin_node(fixture.node());
    EXPECT_GT(statuses.size(), seen) << "the status republishes on its deadline";
    EXPECT_TRUE(executing());
    // The MCU completes the goal: a terminal goal sets no status timer.
    Converter converter;
    tf2_msgs::action::LookupTransform_Result result;
    result.transform.header.frame_id = "b";
    const auto packed = pack_action(
      "tf2_msgs/action/LookupTransform_Result", &result, converter);
    std::vector<std::uint8_t> frame{kHelperActResult, 0x01u, 0x00u, 0x04u};
    frame.insert(frame.end(), packed.begin(), packed.end());
    fixture.deliver_frame(kHelperActions, 3u, frame);
    spin_node(fixture.node());
    fixture.router().transmit();
    const auto terminal = fixture.router().next_deadline();
    ASSERT_TRUE(terminal.has_value());
    EXPECT_EQ(*terminal, std::chrono::milliseconds(4000))
        << "a finished goal leaves the heartbeat alone";
}

// A cancel the MCU never answers reports back on the cancel timeout,
// while the active goal keeps streaming its status underneath.
// covers: SVR-8
TEST_F(RouterNode, PendingCancelTimeoutIsServedOnItsDeadline)
{
    RouterFixture fixture("dl_actcanceltimeout", remapped(), RouterParams{},
      512u, true, action_session_config());
    handshake_with_actions(fixture);
    fixture.advance(250);
    auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
        fixture.node(), "spin");
    ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
    auto goal_future = client->async_send_goal(make_spin_goal());
    bool sent = false;
    for (int i = 0; i < 10 && !sent; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      for (const auto & unit : fixture.drain()) {
        const auto decoded = fixture.checked_decode(unit);
        if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
          decoded[2] == kHelperActGoal)
        {
          sent = true;
        }
      }
    }
    ASSERT_TRUE(sent) << "the GOAL reaches the wire";
    fixture.deliver_frame(kHelperActions, 2u, {kHelperActGoalResp, 0x00u, 0x00u, 0x00u});
    fixture.deliver_frame(kAckTopic, 0u, {kHelperActions, 0x00u});
    rclcpp_action::ClientGoalHandle<tf2_msgs::action::LookupTransform>::SharedPtr handle;
    for (int i = 0; i < 10 && !handle; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      if (goal_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        handle = goal_future.get();
      }
    }
    ASSERT_NE(handle, nullptr) << "the MCU accepts goal 0";
    static_cast<void>(client->async_cancel_goal(handle));
    bool cancel_sent = false;
    for (int i = 0; i < 10 && !cancel_sent; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      for (const auto & unit : fixture.drain()) {
        const auto decoded = fixture.checked_decode(unit);
        if (decoded.size() >= 6u && decoded[0] == kHelperActions &&
          decoded[2] == kHelperActCancel)
        {
          cancel_sent = true;
        }
      }
    }
    ASSERT_TRUE(cancel_sent) << "the CANCEL reaches the wire";
    // The clock sits at the handshake's end, so the cancel was sent at 2750. The MCU acks
    // the CANCEL under its second rel seq, so no retry outlives it.
    for (int i = 0; i < 9; ++i) {
      fixture.advance(500);
      spin_node(fixture.node());
      fixture.deliver_frame(
        kAckTopic, static_cast<std::uint8_t>(i), {kHelperActions, 0x01u});
    }
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(7750));
    fixture.advance(500);
    EXPECT_TRUE(logged_has(fixture.logged(), "never answered the cancel"))
        << "the cancel reports back on its timeout, not on the ceiling";
}

// covers: SVR-8
TEST_F(RouterNode, RosCallTimeoutIsServedOnItsDeadline)
{
    RouterFixture fixture("dl_svctimeout", remapped(), RouterParams{});
    fixture.handshake_with_services();
    auto client = fixture.node()->create_client<std_srvs::srv::Trigger>("reset");
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(10)));
    auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    static_cast<void>(future);
    spin_node(fixture.node());
    fixture.router().transmit();
    bool requested = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcRequest)
      {
        requested = true;
      }
    }
    ASSERT_TRUE(requested) << "the REQUEST reaches the wire on the kick";
    const auto retrying = fixture.router().next_deadline();
    ASSERT_TRUE(retrying.has_value());
    EXPECT_EQ(*retrying, std::chrono::milliseconds(3000))
        << "the unacked REQUEST arms its retry";
    // The MCU stays silent: acks keep the link alive past the call timeout.
    for (int i = 0; i < 9; ++i) {
      fixture.advance(500);
      spin_node(fixture.node());
      fixture.deliver_frame(kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x00u});
    }
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(7500));
    fixture.advance(500);
    EXPECT_TRUE(logged_has(fixture.logged(), "never answered"))
        << "the call drops on its timeout, not on the ceiling";
}

// covers: SVR-8
TEST_F(RouterNode, McuCallWaitsOnARosAnswerQuantum)
{
    RouterFixture fixture("dl_mcucall", remapped(), RouterParams{});
    fixture.handshake_with_services();
    // No ROS server: the call goes out, and the host timeout answers busy.
    fixture.deliver_frame(kServicesTopic, 0u, {kHelperSvcRequest, 0x00u, 0x07u, 0x01u});
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(2505))
        << "a call awaiting its ROS answer re-polls on a short quantum";
    for (int i = 0; i < 9; ++i) {
      fixture.advance(500);
      spin_node(fixture.node());
      fixture.deliver_frame(kAckTopic, static_cast<std::uint8_t>(i), {kServicesTopic, 0x00u});
    }
    const auto late = fixture.router().next_deadline();
    ASSERT_TRUE(late.has_value());
    EXPECT_EQ(*late, std::chrono::milliseconds(7005));
    fixture.advance(495);
    const auto due = fixture.router().next_deadline();
    ASSERT_TRUE(due.has_value());
    EXPECT_EQ(*due, std::chrono::milliseconds(7500));
    fixture.advance(5);
    bool busy = false;
    for (const auto & unit : fixture.drain()) {
      const auto decoded = fixture.checked_decode(unit);
      if (decoded.size() >= 6u && decoded[0] == kServicesTopic &&
        decoded[2] == kHelperSvcResponse && decoded[4] == 0x07u)
      {
        busy = true;
      }
    }
    EXPECT_TRUE(busy) << "the busy answer leaves on the call timeout";
}

// covers: SVR-8
TEST_F(RouterNode, PendingGoalTimeoutIsServedOnItsDeadline)
{
    RouterFixture fixture("dl_acttimeout", remapped(), RouterParams{},
      512u, true, action_session_config());
    handshake_with_actions(fixture);
    auto client = rclcpp_action::create_client<tf2_msgs::action::LookupTransform>(
        fixture.node(), "spin");
    ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(10)));
    static_cast<void>(client->async_send_goal(make_spin_goal()));
    bool sent = false;
    for (int i = 0; i < 10 && !sent; ++i) {
      spin_node(fixture.node());
      fixture.router().transmit();
      for (const auto & unit : fixture.drain()) {
        const auto decoded = fixture.checked_decode(unit);
        if (decoded.size() >= 7u && decoded[0] == kHelperActions &&
          decoded[2] == kHelperActGoal)
        {
          sent = true;
        }
      }
    }
    ASSERT_TRUE(sent) << "the GOAL reaches the wire";
    const auto retrying = fixture.router().next_deadline();
    ASSERT_TRUE(retrying.has_value());
    EXPECT_EQ(*retrying, std::chrono::milliseconds(3000))
        << "the unacked GOAL arms its retry";
    // The clock sits at the handshake's end, so the goal was sent at 2500. The MCU acks
    // the GOAL, so no retry outlives the pending goal itself.
    for (int i = 0; i < 9; ++i) {
      fixture.advance(500);
      spin_node(fixture.node());
      fixture.deliver_frame(
        kAckTopic, static_cast<std::uint8_t>(i), {kHelperActions, 0x00u});
    }
    const auto deadline = fixture.router().next_deadline();
    ASSERT_TRUE(deadline.has_value());
    EXPECT_EQ(*deadline, std::chrono::milliseconds(7500));
    fixture.advance(500);
    EXPECT_TRUE(logged_has(fixture.logged(), "never answered the goal"))
        << "the goal refuses on its timeout, not on the ceiling";
}

// covers: SES-46
TEST_F(RouterNode, ThrottlesPackedPayloadDropWarningsWhileGapsStayExact)
{
    RouterFixture fixture("throttle", remapped(), RouterParams{});
    fixture.handshake();
    constexpr int kDrops = 50;
    for (int i = 0; i < kDrops; ++i) {
    fixture.deliver_frame(kBattery, static_cast<std::uint8_t>(2 * i),
      std::vector<std::uint8_t>{0x00u});
    }
    std::size_t warnings = 0;
    for (const auto & line : fixture.logged()) {
    if (line.find("dropped packed payload") != std::string::npos) {
      ++warnings;
    }
    }
    EXPECT_LE(warnings, 2u) << "fifty drops warn at most twice in one interval";
    std::uint32_t gaps = 0;
    for (const auto & topic : fixture.router().diagnostics().topics) {
    if (topic.topic_id == kBattery) {
      gaps = topic.seq_gaps;
    }
    }
    EXPECT_EQ(gaps, static_cast<std::uint32_t>(kDrops - 1)) << "every gap still counts";
    // Heartbeats keep the link alive across the hold: without MCU traffic
    // the link times out first and the re-emitted warning never comes.
    for (int step = 0; step < 6; ++step) {
    fixture.advance(1000u);
    fixture.deliver_frame(4u, static_cast<std::uint8_t>(step),
      std::vector<std::uint8_t>(8u, 0u));
    }
    fixture.deliver_frame(kBattery, 100u, std::vector<std::uint8_t>{0x00u});
    bool accounted = false;
    for (const auto & line : fixture.logged()) {
    if (line.find("similar") != std::string::npos) {
      accounted = true;
    }
    }
    EXPECT_TRUE(accounted) << "the re-emitted warning accounts the suppressed drops";
}

// covers: LOG-5
TEST_F(RouterNode, SanitisesDeviceTextInTheLogSink)
{
    RouterFixture fixture("sanitise", remapped(), RouterParams{});
    const std::array<std::uint8_t, 8> float_hash = installed_hash("std_msgs/msg/Float32");
    fixture.deliver_frame(kHelperControl, 0u, helper_hello(7u, 1u));
    fixture.advance_past_boot_wait();
    fixture.expect_topic_req(0u);
    const std::string evil("bad\x07name", 8u);
    fixture.deliver_frame(kHelperControl, 1u,
      helper_topic(0u, kBattery, 0x00u, float_hash.data(), "std_msgs/msg/Float32", evil));
    fixture.drain();
    EXPECT_TRUE(logged_has(fixture.logged(), "bad\\x07name"))
        << "the refused name is still named, escaped";
    for (const auto & line : fixture.logged()) {
    for (unsigned char byte : line) {
      EXPECT_GE(byte, 0x20u) << "no raw control byte reaches the sink: " << line;
    }
    }
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

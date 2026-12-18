// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

#ifndef SUPPORT__ROUTER_FIXTURE_HPP_
#define SUPPORT__ROUTER_FIXTURE_HPP_

// Shared by the router test files: the scripted-link fixture behind every
// router test, with the helpers the topic, service and action tests use.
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

std::size_t count_logged(const std::vector<std::string> & logged, const std::string & part)
{
  return static_cast<std::size_t>(std::count_if(logged.begin(), logged.end(),
    [&part](const std::string & line) {return line.find(part) != std::string::npos;}));
}
}  // namespace
}  // namespace test
}  // namespace r2s_bridge

#endif  // SUPPORT__ROUTER_FIXTURE_HPP_

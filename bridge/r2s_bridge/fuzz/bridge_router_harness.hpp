// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Drives one bridge router over an input of decoded-frame records, for
// the router fuzz target and the seed probe: the records share the
// session harness encoding, repeat opcode included, and the router runs
// them through a real node with real type support on the manual clock.
// After every poll the harness asserts the documented resource bounds:
// the announced tables against 255 entries, the tracked MCU parameters
// against their lifetime cap, every announced topic queue against its
// depth, and the poll's log lines against a small constant through
// counting sinks. A broken bound aborts, so the fuzzer keeps it as a
// crasher.
#ifndef BRIDGE__R2S_BRIDGE__FUZZ__BRIDGE_ROUTER_HARNESS_HPP_
#define BRIDGE__R2S_BRIDGE__FUZZ__BRIDGE_ROUTER_HARNESS_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "bridge_session_harness.hpp"
#include "fake_transport.hpp"
#include "frame_helpers.hpp"
#include "manual_clock.hpp"
#include "r2s_bridge/router.hpp"

namespace r2s_bridge
{
namespace fuzz
{

inline void ensure_rclcpp_init()
{
  static const bool inited = [] {
      rclcpp::init(0, nullptr);
      return true;
    }();
  (void)inited;
}

// Asserts the documented router resource bounds after one poll: the
// announced tables stay within 255 entries, the tracked MCU parameters
// within their lifetime cap, every announced topic queue within its
// depth, and the poll's log lines within the per-poll constant.
inline void check_router_bounds(
  Router & router, std::size_t qos_depth, std::size_t log_lines_this_poll)
{
  const Router::Diagnostics snapshot = router.diagnostics();
  check_harness_bound(snapshot.topics.size() <= 255u, "router topics past 255");
  check_harness_bound(snapshot.services.size() <= 255u, "router services past 255");
  check_harness_bound(snapshot.actions.size() <= 255u, "router actions past 255");
  check_harness_bound(
    snapshot.mcu_params <= snapshot.max_mcu_params, "router MCU params past their cap");
  for (const Router::TopicDiagnostics & topic : snapshot.topics) {
    check_harness_bound(
      router.queued(topic.topic_id) <= qos_depth, "router topic queue past its depth");
  }
  check_harness_bound(
    log_lines_this_poll <= kMaxLogLinesPerPoll, "router log lines past the per-poll bound");
}

/// Whether one input of decoded-frame records routes without breaking a bound.
/**
 * One node and router serve the input: the first record is scripted
 * before the first poll and the rest drip one per poll while the link is
 * handshaking or connected, the way the session harness feeds its
 * session. The clocks advance 10 ms between polls, so retries, the boot
 * wait and the link timeout fire inside one input. Each input owns its
 * node, so the per-window endpoint budget never spans two inputs. The
 * connected state may be left again before the last poll, so it is
 * reported from any poll, not from the last one.
 *
 * \param[in] data the records to feed.
 * \param[in] size how many bytes data holds.
 * \return True when any poll leaves the link connected.
 */
inline bool drive_bridge_router(const std::uint8_t * data, std::size_t size)
{
  ensure_rclcpp_init();
  static std::size_t node_count = 0;
  const std::string name = "r2s_fuzz_router_" + std::to_string(node_count++);

  test::ManualClock clock;
  test::ManualClock ros_clock;
  test::FakeTransport transport;

  const std::vector<std::vector<std::uint8_t>> pending = expand_records(data, size);
  if (pending.empty()) {
    return false;
  }
  transport.script_read(test::helper_wire_of(test::helper_with_check(pending[0])));

  auto node = std::make_shared<rclcpp::Node>(name, "robot1");
  RouterParams params;
  params.qos_depth = 3u;
  std::size_t log_lines_this_poll = 0u;
  LogSink counting_sink = [&log_lines_this_poll](SessionLog, const std::string &) {
      ++log_lines_this_poll;
    };
  NodeServiceInterfaces node_services;
  node_services.base = node->get_node_base_interface();
  node_services.graph = node->get_node_graph_interface();
  node_services.services = node->get_node_services_interface();
  Router router(
    node->get_node_topics_interface(),
    [&transport]() {return std::unique_ptr<Transport>(new test::HelperLink(transport));},
    clock, ros_clock, params, counting_sink, SessionConfig{}, counting_sink,
    node->get_node_parameters_interface(), node_services);
  const std::size_t qos_depth = params.qos_depth;
  bool connected = false;
  std::size_t next = 1u;
  router.poll();
  connected = connected || router.diagnostics().link_state == "connected";
  check_router_bounds(router, qos_depth, log_lines_this_poll);
  const std::size_t rounds = 1024u + pending.size();
  for (std::size_t round = 0; round < rounds; ++round) {
    const std::string link_state = router.diagnostics().link_state;
    if (next < pending.size() && (link_state == "handshaking" || link_state == "connected")) {
      transport.script_read(test::helper_wire_of(test::helper_with_check(pending[next])));
      ++next;
    }
    clock.advance(std::chrono::milliseconds(10));
    ros_clock.advance(std::chrono::milliseconds(10));
    log_lines_this_poll = 0u;
    router.poll();
    connected = connected || router.diagnostics().link_state == "connected";
    check_router_bounds(router, qos_depth, log_lines_this_poll);
  }
  return connected;
}

}  // namespace fuzz
}  // namespace r2s_bridge

#endif  // BRIDGE__R2S_BRIDGE__FUZZ__BRIDGE_ROUTER_HARNESS_HPP_

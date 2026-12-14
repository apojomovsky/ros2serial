// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Drives one bridge session over an input of decoded-frame records, for
// the fuzz target and the seed probe: a topic id, a seq, a little-endian
// payload length and the payload per record. The check and the rCOBS go
// over each record, it is scripted through the fake transport, and the
// session is polled on the manual clock. A record with length 0xFFFF
// carries no payload and repeats the previous record: its topic byte is
// the low repeat count byte and its seq byte the high one, so one input
// encodes thousands of frames. Lengths past the 0xFFFF marker never occur
// in real payloads, since the host maximum is 65277, so old seeds parse
// the same as before. After every poll the harness asserts the documented
// resource bounds: the walk sizes against their caps, the refusal set
// against its seven reasons, the pending bytes against the announced
// capacity plus one frame, and the log lines of the poll against a small
// constant through a counting sink. A broken bound aborts, so the fuzzer
// keeps it as a crasher.
#ifndef BRIDGE__R2S_BRIDGE__FUZZ__BRIDGE_SESSION_HARNESS_HPP_
#define BRIDGE__R2S_BRIDGE__FUZZ__BRIDGE_SESSION_HARNESS_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "fake_transport.hpp"
#include "frame_helpers.hpp"
#include "manual_clock.hpp"
#include "r2s_bridge/session.hpp"

namespace r2s_bridge
{
namespace fuzz
{

// How many decoded-frame records one input may expand to. A repeat opcode
// with a huge count stops here, so one input still exercises thousands of
// frames while the run stays short.
constexpr std::size_t kMaxHarnessRecords = 8192u;

// How many log lines one poll may emit on the session sink. One poll moves
// one frame and its timers, and every repeated drop warning holds for
// 5 s after its first line, so a poll that logs past this re-logs one
// frame without a throttle.
constexpr std::size_t kMaxLogLinesPerPoll = 8u;

// How many HELLO refusal reasons the session distinguishes. The set holds
// one entry per reason and clears on every open and close, so a storm of
// distinct invalid HELLOs never grows it past this.
constexpr std::size_t kMaxRefusalReasons = 7u;

inline void check_harness_bound(bool holds, const char * what)
{
  if (!holds) {
    std::fprintf(stderr, "bridge_session_harness: bound broken: %s\n", what);
    std::fflush(stderr);
    std::abort();
  }
}

// Expands the input records, resolving the repeat opcode. Stops at the
// record cap or at a truncated tail, so a hostile tail cannot lengthen
// the run past the cap.
inline std::vector<std::vector<std::uint8_t>> expand_records(
  const std::uint8_t * data, std::size_t size)
{
  std::vector<std::vector<std::uint8_t>> pending;
  std::vector<std::uint8_t> last;
  std::size_t offset = 0;
  while (offset + 4u <= size && pending.size() < kMaxHarnessRecords) {
    const std::uint8_t topic_id = data[offset];
    const std::uint8_t seq = data[offset + 1u];
    const std::size_t length = static_cast<std::size_t>(data[offset + 2u]) |
      (static_cast<std::size_t>(data[offset + 3u]) << 8u);
    offset += 4u;
    if (length == 0xFFFFu) {
      const std::size_t count = static_cast<std::size_t>(topic_id) |
        (static_cast<std::size_t>(seq) << 8u);
      for (std::size_t i = 0; i < count && pending.size() < kMaxHarnessRecords; ++i) {
        if (last.empty()) {
          break;
        }
        pending.push_back(last);
      }
      continue;
    }
    if (length > size - offset) {
      break;
    }
    std::vector<std::uint8_t> decoded{topic_id, seq};
    decoded.insert(decoded.end(), data + offset, data + offset + length);
    offset += length;
    last = decoded;
    pending.push_back(decoded);
  }
  return pending;
}

// Asserts the documented resource bounds after one poll: the walks stay
// within their announced counts and caps, the refusal set within its
// reasons, the pending bytes within the announced capacity plus one
// frame, and the poll's log lines within the per-poll constant.
inline void check_session_bounds(
  const Session & session, const SessionConfig & config, std::size_t log_lines_this_poll)
{
  const Session::WalkCollected sizes = session.walk_collected();
  check_harness_bound(sizes.topics <= 255u, "topic walk past 255");
  check_harness_bound(
    sizes.params <= static_cast<std::size_t>(config.max_params), "param walk past its cap");
  check_harness_bound(
    sizes.services <= static_cast<std::size_t>(config.max_services),
    "service walk past its cap");
  check_harness_bound(
    sizes.actions <= static_cast<std::size_t>(config.max_actions), "action walk past its cap");
  check_harness_bound(
    session.topics().size() <= 255u, "committed topics past 255");
  check_harness_bound(
    session.params().size() <= static_cast<std::size_t>(config.max_params),
    "committed params past their cap");
  check_harness_bound(
    session.services().size() <= static_cast<std::size_t>(config.max_services),
    "committed services past their cap");
  check_harness_bound(
    session.actions().size() <= static_cast<std::size_t>(config.max_actions),
    "committed actions past their cap");
  check_harness_bound(
    session.hello_refusal_reasons() <= kMaxRefusalReasons, "refusal set past its reasons");
  check_harness_bound(
    session.pending_bytes() <=
    static_cast<std::size_t>(session.mcu_rx_capacity()) + session.mcu_max_frame(),
    "pending bytes past capacity plus one frame");
  check_harness_bound(
    log_lines_this_poll <= kMaxLogLinesPerPoll, "log lines past the per-poll bound");
}

/// Whether one input of decoded-frame records reaches the connected state.
/**
 * At most kMaxHarnessRecords are read, the repeat opcode included. The
 * first is scripted before the first poll and the rest drip one per poll
 * once the session is handshaking or connected: the boot wait is
 * transmit-silent, so answers scripted up front would be stale before the
 * walk starts, while on a real link the MCU only answers after the walk
 * asks. The clocks advance 10 ms between polls, so timers, retries, the
 * link timeout and the boot wait fire inside one input, and the budget
 * covers a second full walk after a reset. The connected state may be
 * left again before the last poll, so it is reported from any poll, not
 * from the last one.
 *
 * \param[in] data the records to feed.
 * \param[in] size how many bytes data holds.
 * \return True when any poll leaves the session connected.
 */
inline bool drive_bridge_session(const std::uint8_t * data, std::size_t size)
{
  test::ManualClock clock;
  test::ManualClock ros_clock;
  test::FakeTransport transport;

  const std::vector<std::vector<std::uint8_t>> pending = expand_records(data, size);
  if (pending.empty()) {
    return false;
  }
  transport.script_read(test::helper_wire_of(test::helper_with_check(pending[0])));

  const SessionConfig config;
  std::size_t log_lines_this_poll = 0u;
  SessionEvents events;
  events.log = [&log_lines_this_poll](SessionLog, const std::string &) {
      ++log_lines_this_poll;
    };
  events.user_frame = [](std::uint8_t, const std::vector<std::uint8_t> &) {};
  Session session(
    config, clock, ros_clock,
    [&transport]() {
      return std::unique_ptr<Transport>(new test::HelperLink(transport));
    },
    [](const TopicInfo &) {return std::uint8_t{0};}, events,
    [](const ServiceInfo &) {return std::uint8_t{0};},
    [](const ActionInfo &) {return std::uint8_t{0};});
  bool connected = false;
  std::size_t next = 1u;
  session.poll();
  connected = connected || session.state() == SessionState::kConnected;
  check_session_bounds(session, config, log_lines_this_poll);
  const std::size_t rounds = 1024u + pending.size();
  for (std::size_t round = 0; round < rounds; ++round) {
    const SessionState state = session.state();
    if (next < pending.size() &&
      (state == SessionState::kHandshaking || state == SessionState::kConnected))
    {
      transport.script_read(test::helper_wire_of(test::helper_with_check(pending[next])));
      ++next;
    }
    clock.advance(std::chrono::milliseconds(10));
    ros_clock.advance(std::chrono::milliseconds(10));
    log_lines_this_poll = 0u;
    session.poll();
    connected = connected || session.state() == SessionState::kConnected;
    check_session_bounds(session, config, log_lines_this_poll);
  }
  return connected;
}

}  // namespace fuzz
}  // namespace r2s_bridge

#endif  // BRIDGE__R2S_BRIDGE__FUZZ__BRIDGE_SESSION_HARNESS_HPP_

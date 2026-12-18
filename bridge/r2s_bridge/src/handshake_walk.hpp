// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// One handshake walk: the request per index, its retries and deadline, the
// cap and the collected entries. The session sends and parses; the walk only
// keeps the state the topic, parameter, service and action walks share.
#ifndef HANDSHAKE_WALK_HPP_
#define HANDSHAKE_WALK_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace r2s_bridge
{

/// Walks one announced table, one request per index.
/**
 * Plain state with no clock or link: the caller passes the time in, sends
 * request() itself and calls sent() once the request is queued, so each
 * walk keeps its own channel and sequence numbering.
 *
 * \tparam Info the collected entry; seen() needs an `index` member, so a
 *   walk whose entries carry none never calls it.
 */
template<typename Info>
class HandshakeWalk
{
public:
  /// Builds an idle walk.
  /**
   * \param[in] opcode the request opcode that leads request().
   * \param[in] timeout_ms how long one request waits for its answer.
   * \param[in] max_retries the resends allowed per index before giving up.
   */
  HandshakeWalk(std::uint8_t opcode, std::int64_t timeout_ms, int max_retries)
  : opcode_(opcode), timeout_ms_(timeout_ms), max_retries_(max_retries)
  {
  }

  /// Starts at index 0 over count entries, keeping at most cap of them.
  /**
   * The collected entries stay: clear() drops them, since a restarted
   * handshake and a started walk drop them at different times.
   *
   * \param[in] count how many entries the HELLO announced.
   * \param[in] cap the most entries the walk may collect; the default means
   *   none, which the topic walk relies on, since topics have no cap.
   */
  void start(std::uint8_t count, std::size_t cap = std::numeric_limits<std::size_t>::max())
  {
    active_ = true;
    count_ = count;
    cap_ = cap;
    index_ = 0;
    retries_ = 0;
  }

  /// Ends the walk; the index, retries and entries stay as they were.
  void stop() {active_ = false;}

  /// Moves back to index 0 with no retries spent, without starting.
  void rewind()
  {
    index_ = 0;
    retries_ = 0;
  }

  /// Drops the collected entries.
  void clear() {collected.clear();}

  /// Whether the walk waits for an answer.
  bool active() const {return active_;}

  /// The index under request.
  std::uint8_t index() const {return index_;}

  /// Whether the index under request lies inside the announced count.
  bool pending() const {return index_ < count_;}

  /// The request payload for the index under request: the opcode, then the index.
  std::vector<std::uint8_t> request() const {return {opcode_, index_};}

  /// Arms the timeout for a request queued at now_ms.
  void sent(std::int64_t now_ms) {deadline_ms_ = now_ms + timeout_ms_;}

  /// The steady millisecond the request under way times out.
  std::int64_t deadline_ms() const {return deadline_ms_;}

  /// Whether the request under way has timed out at now_ms.
  bool due(std::int64_t now_ms) const {return now_ms >= deadline_ms_;}

  /// Spends one retry on the index under request.
  /**
   * \return true when a resend is allowed, false once every retry is spent.
   */
  bool retry()
  {
    if (retries_ >= max_retries_) {
      return false;
    }
    ++retries_;
    return true;
  }

  /// Whether an entry with this wire index was already collected.
  bool seen(std::uint8_t index) const
  {
    for (const Info & entry : collected) {
      if (entry.index == index) {
        return true;
      }
    }
    return false;
  }

  /// Whether collecting one more entry would pass the cap.
  bool full() const {return collected.size() >= cap_;}

  /// Moves to the next index with fresh retries.
  /**
   * The index never wraps: past 255 the walk is over, since no count
   * reaches 256.
   *
   * \return true while the new index lies inside the announced count.
   */
  bool advance()
  {
    if (index_ == std::numeric_limits<std::uint8_t>::max()) {
      return false;
    }
    ++index_;
    retries_ = 0;
    return index_ < count_;
  }

  /// The entries collected so far, in announcement order.
  std::vector<Info> collected;

private:
  std::uint8_t opcode_;
  std::int64_t timeout_ms_;
  int max_retries_;
  bool active_ = false;
  std::uint8_t count_ = 0;
  std::size_t cap_ = 0;
  std::uint8_t index_ = 0;
  int retries_ = 0;
  std::int64_t deadline_ms_ = 0;
};

}  // namespace r2s_bridge

#endif  // HANDSHAKE_WALK_HPP_

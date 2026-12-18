// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// One reliable stream: the stop-and-wait sender and the at-most-once
// receiver every reliable channel runs ([REL-2], [REL-7], [REL-8]). Plain
// state with no clock or link: the caller passes the time in and transmits
// the returned bytes itself, so topic ids and frame seqs stay with the
// caller while the stream numbers rel_seqs.
#ifndef RELIABLE_STREAM_HPP_
#define RELIABLE_STREAM_HPP_

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace r2s_bridge
{

/// One stop-and-wait reliable stream in both directions.
/**
 * The sender keeps one outstanding frame with its timer and retries, one
 * pending payload per key plus one priority payload, and the next rel_seq.
 * The receiver keeps the last applied rel_seq. Payloads enter without the
 * rel_seq byte, which the stream inserts at index 1 on emission, where
 * every reliable payload carries it.
 *
 * A blocked link holds the retry without spending one: the caller reports
 * whether the link drained, and the stream only rearms the deadline on an
 * emission it actually handed out.
 */
class ReliableStream
{
public:
  /// One payload outstanding, resent every 500 ms ([REL-2]).
  static constexpr std::int64_t kRetryMs = 500;
  /// A frame drops after 3 retries ([REL-2]).
  static constexpr int kMaxRetries = 3;
  /// The rel_seq byte inside every reliable payload.
  static constexpr std::size_t kRelSeqIndex = 1;

  /// One timer pass: the frame to emit, if any, and the frame that gave up.
  struct PollResult
  {
    /// Bytes to transmit, with rel_seq set; nullopt when nothing goes out.
    std::optional<std::vector<std::uint8_t>> emit;
    /// The outstanding frame, once its retries are spent; nullopt otherwise.
    std::optional<std::vector<std::uint8_t>> dropped;
  };

  /// Queues one payload behind the outstanding frame, at most one per key.
  /**
   * A payload for a key already queued replaces it in place and counts it
   * ([REL-7]). With nothing outstanding the payload goes out at once with
   * the next rel_seq.
   *
   * \param[in] key which pending slot the payload competes for.
   * \param[in] payload the frame payload without the rel_seq byte.
   * \param[in] now_ms the steady millisecond stamping this emission.
   * \return The bytes to transmit, with rel_seq set, or nullopt when queued.
   * \pre payload holds at least the opcode byte.
   */
  std::optional<std::vector<std::uint8_t>> send(
    std::uint8_t key, std::vector<std::uint8_t> payload, std::int64_t now_ms)
  {
    if (!out_active_) {
      return launch(std::move(payload), now_ms);
    }
    const auto found = pending_.find(key);
    if (found != pending_.end()) {
      found->second = std::move(payload);
      ++replaced_;
    } else {
      pending_.emplace(key, std::move(payload));
    }
    return std::nullopt;
  }

  /// Queues one payload ahead of the keyed ones, replacing any earlier one.
  /**
   * The priority payload answers a live call under its own retry, so it
   * promotes before every keyed payload. With nothing outstanding it goes
   * out at once with the next rel_seq, like send().
   *
   * \param[in] payload the frame payload without the rel_seq byte.
   * \param[in] now_ms the steady millisecond stamping this emission.
   * \return The bytes to transmit, with rel_seq set, or nullopt when queued.
   * \pre payload holds at least the opcode byte.
   */
  std::optional<std::vector<std::uint8_t>> send_priority(
    std::vector<std::uint8_t> payload, std::int64_t now_ms)
  {
    if (!out_active_) {
      return launch(std::move(payload), now_ms);
    }
    if (priority_active_) {
      ++replaced_;
    }
    priority_ = std::move(payload);
    priority_active_ = true;
    return std::nullopt;
  }

  /// One timer pass: a due retry, or the give-up with its promotion.
  /**
   * A due retry goes out under the same rel_seq. A retry the link cannot
   * take holds without spending one, like a frame the link never carried.
   * A frame with no retries left drops and counts, and the next pending
   * payload promotes with a fresh rel_seq.
   *
   * \param[in] now_ms the steady millisecond to compare the deadline with.
   * \param[in] can_send whether the link drained since the last pass.
   * \return The emission and the give-up, each set only when it happened.
   */
  PollResult poll(std::int64_t now_ms, bool can_send)
  {
    if (!out_active_ || now_ms < out_deadline_ms_) {
      return {};
    }
    if (!can_send) {
      return {};
    }
    if (out_retries_ >= kMaxRetries) {
      std::vector<std::uint8_t> dropped = std::move(out_bytes_);
      out_active_ = false;
      ++dropped_;
      return {promote(now_ms), std::move(dropped)};
    }
    ++out_retries_;
    out_deadline_ms_ = now_ms + kRetryMs;
    return {out_bytes_, std::nullopt};
  }

  /// Answers one ack: the matching one clears the frame and promotes next.
  /**
   * Anything else is a duplicate or a stranger and changes nothing.
   *
   * \param[in] rel_seq the acked rel_seq.
   * \param[in] now_ms the steady millisecond stamping the promotion.
   * \return The promoted bytes, or nullopt when nothing follows.
   */
  std::optional<std::vector<std::uint8_t>> on_ack(std::uint8_t rel_seq, std::int64_t now_ms)
  {
    if (!out_active_ || rel_seq != out_rel_) {
      return std::nullopt;
    }
    out_active_ = false;
    return promote(now_ms);
  }

  /// The receiver rule ([REL-8]): the caller acks every frame, and the
  /// frame applies at most once.
  /**
   * A frame applies when its rel_seq differs from the last applied, or
   * when none was applied since the last restart; it then becomes the
   * last applied. A repeat of the last applied is acked and never applied.
   *
   * \param[in] rel_seq the received rel_seq.
   * \return True when the frame applies.
   */
  bool should_apply(std::uint8_t rel_seq)
  {
    if (last_applied_.has_value() && *last_applied_ == rel_seq) {
      return false;
    }
    last_applied_ = rel_seq;
    return true;
  }

  /// Drops the outstanding and pending frames ([REL-5]).
  /**
   * The numbering and the last applied survive: the handshake restarts
   * them itself once the next walk starts.
   */
  void drop()
  {
    out_active_ = false;
    out_bytes_.clear();
    pending_.clear();
    priority_.clear();
    priority_active_ = false;
  }

  /// Drops everything, restarts the numbering and forgets the last applied.
  void restart()
  {
    drop();
    next_rel_ = 0;
    last_applied_.reset();
  }

  /// Whether a frame waits for its ack.
  bool outstanding() const {return out_active_;}

  /// The steady millisecond the outstanding frame goes out again.
  /**
   * \return The deadline, or nullopt with nothing outstanding.
   */
  std::optional<std::int64_t> deadline_ms() const
  {
    if (!out_active_) {
      return std::nullopt;
    }
    return out_deadline_ms_;
  }

  /// Frames the spent retries dropped ([REL-2]).
  std::uint32_t dropped() const {return dropped_;}

  /// Queued payloads a newer payload to the same slot replaced.
  std::uint32_t replaced() const {return replaced_;}

private:
  // Numbers one payload with the next rel_seq and arms its timer.
  std::optional<std::vector<std::uint8_t>> launch(
    std::vector<std::uint8_t> payload, std::int64_t now_ms)
  {
    const std::uint8_t rel_seq = next_rel_++;
    payload.insert(payload.begin() + kRelSeqIndex, rel_seq);
    out_bytes_ = payload;
    out_active_ = true;
    out_rel_ = rel_seq;
    out_retries_ = 0;
    out_deadline_ms_ = now_ms + kRetryMs;
    return payload;
  }

  // The priority payload promotes before the keyed ones, in key order.
  std::optional<std::vector<std::uint8_t>> promote(std::int64_t now_ms)
  {
    if (priority_active_) {
      priority_active_ = false;
      return launch(std::move(priority_), now_ms);
    }
    if (pending_.empty()) {
      return std::nullopt;
    }
    const auto next = pending_.begin();
    std::vector<std::uint8_t> payload = std::move(next->second);
    pending_.erase(next);
    return launch(std::move(payload), now_ms);
  }

  bool out_active_ = false;
  std::vector<std::uint8_t> out_bytes_;
  std::uint8_t out_rel_ = 0;
  int out_retries_ = 0;
  std::int64_t out_deadline_ms_ = 0;
  std::map<std::uint8_t, std::vector<std::uint8_t>> pending_;
  bool priority_active_ = false;
  std::vector<std::uint8_t> priority_;
  std::uint8_t next_rel_ = 0;
  std::optional<std::uint8_t> last_applied_;
  std::uint32_t dropped_ = 0;
  std::uint32_t replaced_ = 0;
};

}  // namespace r2s_bridge

#endif  // RELIABLE_STREAM_HPP_

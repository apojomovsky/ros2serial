// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// Host-to-MCU pacing (spec/protocol.md, 8.4).
#include "r2s_bridge/scheduler.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace r2s_bridge
{

void Scheduler::configure(
  std::vector<SchedulerTopic> topics, double budget_bytes_per_sec,
  double max_burst_bytes)
{
  if (budget_bytes_per_sec < 0.0 || max_burst_bytes < 0.0) {
    throw std::invalid_argument("r2s_bridge::Scheduler: the budget and burst must not be negative");
  }
  entries_.clear();
  for (const SchedulerTopic & topic : topics) {
    if (topic.rate_hz < 0.0) {
      throw std::invalid_argument("r2s_bridge::Scheduler: the rate must not be negative");
    }
    Entry entry;
    entry.topic = topic;
    // Buckets start full, so a first frame never waits for tokens.
    entry.rate_tokens = 1.0;
    entries_.push_back(entry);
  }
  cursor_ = 0;
  budget_bytes_per_sec_ = budget_bytes_per_sec;
  // The burst carries at least one frame of the caller's maximum, so a
  // large frame goes out instead of stalling; the refill rate still caps
  // the average ([SES-28]).
  set_max_burst(max_burst_bytes);
  budget_tokens_ = budget_capacity_;
  budget_started_ = false;
}

void Scheduler::add_topic(SchedulerTopic topic)
{
  if (topic.rate_hz < 0.0) {
    throw std::invalid_argument("r2s_bridge::Scheduler: the rate must not be negative");
  }
  if (find(topic.topic_id) != nullptr) {
    return;
  }
  Entry entry;
  entry.topic = topic;
  entry.rate_tokens = 1.0;
  entries_.push_back(entry);
}

void Scheduler::set_max_burst(double max_burst_bytes)
{
  if (max_burst_bytes < 0.0) {
    throw std::invalid_argument("r2s_bridge::Scheduler: the burst must not be negative");
  }
  budget_capacity_ = budget_bytes_per_sec_ > 0.0 ? std::max(budget_bytes_per_sec_,
      max_burst_bytes) : 0.0;
  budget_tokens_ = std::min(budget_tokens_, budget_capacity_);
}

void Scheduler::submit(std::uint8_t topic_id, std::vector<std::uint8_t> payload)
{
  Entry *entry = find(topic_id);
  if (entry == nullptr) {
    return;
  }
  if (entry->topic.keep_latest) {
    if (!entry->queue.empty()) {
      ++entry->dropped;
    }
    entry->queue.clear();
    entry->queue.push_back(std::move(payload));
    return;
  }
  const std::size_t bound = entry->topic.queue_bound < 1u ? 1u : entry->topic.queue_bound;
  while (entry->queue.size() >= bound) {
    entry->queue.erase(entry->queue.begin());
    ++entry->dropped;
  }
  entry->queue.push_back(std::move(payload));
}

void Scheduler::accrue_entry(Entry & entry, std::chrono::nanoseconds now)
{
  if (entry.topic.rate_hz <= 0.0) {
    return;
  }
  if (!entry.seen) {
    entry.seen = true;
    entry.last_seen = now;
    return;
  }
  const double elapsed = std::chrono::duration<double>(now - entry.last_seen).count();
  entry.last_seen = now;
  entry.rate_tokens = std::min(1.0, entry.rate_tokens + elapsed * entry.topic.rate_hz);
}

void Scheduler::accrue_budget(std::chrono::nanoseconds now)
{
  if (!budget_started_) {
    budget_started_ = true;
    budget_seen = now;
    return;
  }
  const double elapsed = std::chrono::duration<double>(now - budget_seen).count();
  budget_seen = now;
  budget_tokens_ = std::min(budget_capacity_, budget_tokens_ + elapsed * budget_bytes_per_sec_);
}
std::optional<std::chrono::nanoseconds> Scheduler::next_deadline(
  std::chrono::nanoseconds now) const
{
  std::optional<std::chrono::nanoseconds> out;
  for (const Entry & entry : entries_) {
    if (entry.queue.empty()) {
      continue;
    }
    const std::size_t bytes = encoded_frame_bound(entry.queue.front().size());
    // The rate permit, from the tokens the next poll would accrue.
    double rate_need_s = 0.0;
    if (entry.topic.rate_hz > 0.0) {
      double tokens = entry.rate_tokens;
      if (entry.seen) {
        const double elapsed =
          std::chrono::duration<double>(now - entry.last_seen).count();
        tokens = std::min(1.0, tokens + elapsed * entry.topic.rate_hz);
      }
      if (tokens < 1.0) {
        rate_need_s = (1.0 - tokens) / entry.topic.rate_hz;
      }
    }
    // The global bytes, the same way. A zero budget holds no tokens
    // against a nonzero frame, so a queued frame under one never comes due.
    double budget_need_s = 0.0;
    if (budget_bytes_per_sec_ <= 0.0) {
      continue;
    }
    double tokens = budget_tokens_;
    if (budget_started_) {
      const double elapsed =
        std::chrono::duration<double>(now - budget_seen).count();
      tokens = std::min(budget_capacity_, tokens + elapsed * budget_bytes_per_sec_);
    }
    if (tokens < static_cast<double>(bytes)) {
      budget_need_s = (static_cast<double>(bytes) - tokens) / budget_bytes_per_sec_;
    }
    const auto need = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(std::max(rate_need_s, budget_need_s)));
    const std::chrono::nanoseconds at = now + need;
    if (!out.has_value()) {
      out = at;
      continue;
    }
    if (at < *out) {
      out = at;
    }
  }
  return out;
}

std::size_t Scheduler::queued(std::uint8_t topic_id) const
{
  const Entry *entry = find(topic_id);
  return entry == nullptr ? 0u : entry->queue.size();
}

std::size_t Scheduler::dropped(std::uint8_t topic_id) const
{
  const Entry *entry = find(topic_id);
  return entry == nullptr ? 0u : entry->dropped;
}

void Scheduler::drop_disconnected()
{
  for (Entry & entry : entries_) {
    entry.not_connected_dropped += entry.queue.size();
    entry.queue.clear();
  }
}

std::size_t Scheduler::not_connected_dropped(std::uint8_t topic_id) const
{
  const Entry *entry = find(topic_id);
  return entry == nullptr ? 0u : entry->not_connected_dropped;
}

std::size_t Scheduler::encoded_frame_bound(std::size_t packed_size)
{
  const std::size_t decoded = packed_size + 4u;
  return decoded + decoded / 254u + 2u;
}

const Scheduler::Entry * Scheduler::find(std::uint8_t topic_id) const
{
  for (const Entry & entry : entries_) {
    if (entry.topic.topic_id == topic_id) {
      return &entry;
    }
  }
  return nullptr;
}

Scheduler::Entry * Scheduler::find(std::uint8_t topic_id)
{
  for (Entry & entry : entries_) {
    if (entry.topic.topic_id == topic_id) {
      return &entry;
    }
  }
  return nullptr;
}

}  // namespace r2s_bridge

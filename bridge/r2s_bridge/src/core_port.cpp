// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The core's port seam for the bridge: one slot per live link, each with
// the transport and clock one FrameReader's framer instance reads through.
// Each slot stages one transport read into many framer bytes, so the
// framer's single-byte reads cost no syscall until the stash runs dry.
#include "core_port.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

extern "C" {
#include "r2s/r2s_port.h"
}

namespace
{
// The tick is the clock's whole milliseconds, so it wraps every 49 days and
// stays an integer division like the MCU's tick_hz math.
constexpr std::int64_t kNanosecondsPerTick = 1000000;

// One transport read fills this many bytes at once: the framer asks for one
// byte at a time, so an unbuffered seam pays one read(2) per byte. The
// stash serves those single-byte reads until it runs dry.
constexpr std::size_t kReadChunk = 4096;

struct Slot
{
  r2s_bridge::Transport *transport = nullptr;
  const r2s_bridge::Clock *clock = nullptr;
  bool fault = false;
  std::vector<std::uint8_t> staged;
  std::size_t staged_pos = 0;
};

static_assert(R2S_MAX_LINKS > 1, "the bridge frames several links in one process");
std::array<Slot, R2S_MAX_LINKS> slots;
// Two components in one process open at once, so the claim and the release
// serialize here. Reads stay out: each link touches its own slot alone.
std::mutex slots_mutex;
}  // namespace

namespace r2s_bridge
{

std::uint8_t attach_core_port(Transport & transport, const Clock & clock)
{
  std::lock_guard<std::mutex> guard(slots_mutex);
  for (std::size_t link = 0; link < slots.size(); link++) {
    if (slots[link].transport == nullptr) {
      slots[link].transport = &transport;
      slots[link].clock = &clock;
      slots[link].fault = false;
      slots[link].staged.clear();
      slots[link].staged_pos = 0;
      return static_cast<std::uint8_t>(link);
    }
  }
  throw std::logic_error("no free core port slot: at most " + std::to_string(R2S_MAX_LINKS) +
                           " live links per process");
}

void detach_core_port(std::uint8_t link)
{
  std::lock_guard<std::mutex> guard(slots_mutex);
  slots[link].transport = nullptr;
  slots[link].clock = nullptr;
  slots[link].fault = false;
  slots[link].staged.clear();
  slots[link].staged_pos = 0;
}

bool link_faulted(std::uint8_t link)
{
  return slots[link].fault;
}

void clear_link_fault(std::uint8_t link)
{
  slots[link].fault = false;
}

std::size_t core_port_live_slots()
{
  std::lock_guard<std::mutex> guard(slots_mutex);
  std::size_t live = 0;
  for (const Slot & slot : slots) {
    if (slot.transport != nullptr) {
      ++live;
    }
  }
  return live;
}

}  // namespace r2s_bridge

extern "C" uint16_t r2s_port_read_link(uint8_t link, uint8_t *buf, uint16_t max)
{
  Slot & slot = slots[link];
  if (slot.transport == nullptr) {
    return 0u;
  }
  // Serve from the stash first: one transport read fills it, and the
  // framer's chunked reads cost no syscall until it runs dry. The
  // framer always asks for at least one byte, so max is never 0 here.
  uint16_t served = 0u;
  while (slot.staged_pos < slot.staged.size() && served < max) {
    buf[served++] = slot.staged[slot.staged_pos++];
  }
  if (slot.staged_pos == slot.staged.size()) {
    slot.staged.clear();
    slot.staged_pos = 0;
  }
  if (served == max) {
    return served;
  }
  // The stash is dry: one transport read refills it. A read bigger than
  // the chunk bypasses the stash, so a large caller never pays for a copy.
  const std::size_t want = static_cast<std::size_t>(max) - served;
  if (want > kReadChunk) {
    const r2s_bridge::IoResult got = slot.transport->read(
      buf + served, want);
    if (got.status == r2s_bridge::IoStatus::kOk) {
      return static_cast<uint16_t>(served + got.bytes);
    }
    if (got.status != r2s_bridge::IoStatus::kWouldBlock) {
      slot.fault = true;
    }
    return served;
  }
  std::array<std::uint8_t, kReadChunk> chunk{};
  const r2s_bridge::IoResult got = slot.transport->read(chunk.data(), chunk.size());
  if (got.status != r2s_bridge::IoStatus::kOk) {
    if (got.status != r2s_bridge::IoStatus::kWouldBlock) {
      slot.fault = true;
    }
    return served;
  }
  // kOk moves at least one byte by the Transport contract, so got.bytes
  // is never 0 here.
  const std::size_t take = std::min(want, got.bytes);
  for (std::size_t i = 0; i < take; i++) {
    buf[served++] = chunk[i];
  }
  for (std::size_t i = take; i < got.bytes; i++) {
    slot.staged.push_back(chunk[i]);
  }
  return served;
}

extern "C" uint32_t r2s_port_tick_link(uint8_t link)
{
  const Slot & slot = slots[link];
  if (slot.clock == nullptr) {
    return 0u;
  }
  return static_cast<uint32_t>(slot.clock->now().count() / kNanosecondsPerTick);
}

extern "C" uint16_t r2s_port_read(uint8_t *buf, uint16_t max)
{
  // The singleton's link: single-link callers keep working without change.
  return r2s_port_read_link(0u, buf, max);
}

extern "C" uint32_t r2s_port_tick(void)
{
  return r2s_port_tick_link(0u);
}

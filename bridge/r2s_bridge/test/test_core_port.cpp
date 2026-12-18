// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The core port with one slot per live link: reads and ticks come from the
// slot's own transport and clock, a fault marks only its own slot, and
// attaching past the table throws instead of sharing a link.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "core_port.hpp"
#include "fake_transport.hpp"
#include "manual_clock.hpp"

extern "C" {
#include "r2s/r2s_port.h"
}

namespace r2s_bridge
{
namespace test
{
namespace
{

TEST(CorePort, ReadsEmptyAndTicksZeroWithoutASlot)
{
    std::uint8_t buffer[4]{0xAA, 0xBB, 0xCC, 0xDD};

    EXPECT_EQ(r2s_port_read_link(3u, buffer, sizeof buffer), 0u);
    EXPECT_EQ(buffer[0], 0xAAu) << "no byte is written without a transport";
    EXPECT_FALSE(link_faulted(3u)) << "an empty read is not a link fault";
    EXPECT_EQ(r2s_port_tick_link(3u), 0u);
}

TEST(CorePort, AttachHandsOutOneSlotPerPair)
{
    FakeTransport first_transport;
    FakeTransport second_transport;
    ManualClock first_clock;
    ManualClock second_clock;

    const std::uint8_t first = attach_core_port(first_transport, first_clock);
    const std::uint8_t second = attach_core_port(second_transport, second_clock);
    EXPECT_NE(first, second);

    detach_core_port(first);
    detach_core_port(second);
}

TEST(CorePort, DetachFreesTheSlotForReuse)
{
    FakeTransport transport;
    ManualClock clock;

    const std::uint8_t link = attach_core_port(transport, clock);
    detach_core_port(link);
  // Attaching again after the detach must not throw: the slot is free.
    detach_core_port(attach_core_port(transport, clock));
}

TEST(CorePort, LiveSlotsCountsOnlyAttachedLinks)
{
    FakeTransport first_transport;
    FakeTransport second_transport;
    ManualClock clock;
    const std::size_t before = core_port_live_slots();
    const std::uint8_t first = attach_core_port(first_transport, clock);
    EXPECT_EQ(core_port_live_slots(), before + 1u);
    const std::uint8_t second = attach_core_port(second_transport, clock);
    EXPECT_EQ(core_port_live_slots(), before + 2u);
    detach_core_port(first);
    EXPECT_EQ(core_port_live_slots(), before + 1u);
    detach_core_port(second);
    EXPECT_EQ(core_port_live_slots(), before);
}

TEST(CorePort, AttachPastACapacityTableThrows)
{
    FakeTransport transport;
    ManualClock clock;
    std::vector<std::uint8_t> links;

    for (std::uint8_t n = 0; n < R2S_MAX_LINKS; n++) {
    links.push_back(attach_core_port(transport, clock));
    }
    EXPECT_THROW(attach_core_port(transport, clock), std::logic_error);

    for (const std::uint8_t link : links) {
    detach_core_port(link);
    }
}

TEST(CorePort, AFaultMarksOnlyItsOwnSlot)
{
    FakeTransport first_transport;
    FakeTransport second_transport;
    ManualClock clock;
    std::uint8_t buffer[4]{};

    const std::uint8_t first = attach_core_port(first_transport, clock);
    const std::uint8_t second = attach_core_port(second_transport, clock);

    first_transport.close();
    EXPECT_EQ(r2s_port_read_link(first, buffer, sizeof buffer), 0u);
    EXPECT_TRUE(link_faulted(first));
    EXPECT_FALSE(link_faulted(second));

    clear_link_fault(first);
    EXPECT_FALSE(link_faulted(first));

    detach_core_port(first);
    detach_core_port(second);
}

TEST(CorePort, PlainSeamReachesTheDefaultLink)
{
  // The plain seam is the singleton's link. An empty table hands the first
  // attach slot 0, so the plain functions below reach that slot's pair.
    FakeTransport transport;
    ManualClock clock(std::chrono::milliseconds(40));
    std::vector<std::uint8_t> links;

    for (std::uint8_t n = 0; n < R2S_MAX_LINKS; n++) {
    links.push_back(attach_core_port(transport, clock));
    }
    for (const std::uint8_t link : links) {
    detach_core_port(link);
    }
    const std::uint8_t link = attach_core_port(transport, clock);
    EXPECT_EQ(link, 0u);

    transport.script_read(std::vector<std::uint8_t>{0x11, 0x22});
    std::uint8_t buffer[4]{0xAA, 0xBB, 0xCC, 0xDD};
    EXPECT_EQ(r2s_port_read(buffer, sizeof buffer), 2u);
    EXPECT_EQ(buffer[0u], 0x11u);
    EXPECT_EQ(buffer[1u], 0x22u);
    EXPECT_EQ(r2s_port_tick(), 40u);

    detach_core_port(link);
}

TEST(CorePort, EachSlotTicksItsOwnClock)
{
    FakeTransport first_transport;
    FakeTransport second_transport;
    ManualClock first_clock(std::chrono::milliseconds(40));
    ManualClock second_clock(std::chrono::milliseconds(90));

    const std::uint8_t first = attach_core_port(first_transport, first_clock);
    const std::uint8_t second = attach_core_port(second_transport, second_clock);

    EXPECT_EQ(r2s_port_tick_link(first), 40u);
    EXPECT_EQ(r2s_port_tick_link(second), 90u);

    detach_core_port(first);
    detach_core_port(second);
}

TEST(CorePort, ConcurrentAttachHandsOutDistinctSlots)
{
  // Eight threads storm the table the way two bridges open at once: a
  // barrier lines every round up, so each round's claims overlap. The
  // check counts live holders per slot: checking out before the detach
  // keeps a handed-back slot from reading as double-held, while the table
  // itself still shows the slot taken, so a real double grant always
  // overlaps in the count.
    constexpr int kThreads = 8;
    constexpr int kRounds = 200;
    std::atomic<int> arrived{0};
    std::atomic<int> generation{0};
    std::mutex record_mutex;
    std::map<std::uint8_t, int> held;
    ASSERT_LT(kThreads, R2S_MAX_LINKS) << "the herd must fit the table";
    auto worker = [&]() {
      FakeTransport transport;
      ManualClock clock;
      for (int round = 0; round < kRounds; ++round) {
        const int gen = generation.load();
        if (arrived.fetch_add(1) + 1 == kThreads) {
          arrived.store(0);
          generation.fetch_add(1);
        } else {
          while (generation.load() == gen) {
            std::this_thread::yield();
          }
        }
        try {
          const std::uint8_t link = attach_core_port(transport, clock);
          {
            std::lock_guard<std::mutex> guard(record_mutex);
            EXPECT_EQ(++held[link], 1) << "two threads hold one slot";
          }
          {
            std::lock_guard<std::mutex> guard(record_mutex);
            --held[link];
          }
          detach_core_port(link);
        } catch (const std::logic_error &) {
        }
      }
    };
    std::vector<std::thread> threads;
    for (int i = 0; i < kThreads; ++i) {
      threads.emplace_back(worker);
    }
    for (auto & thread : threads) {
      thread.join();
    }
    for (const auto & entry : held) {
      EXPECT_EQ(entry.second, 0) << "slot " << static_cast<int>(entry.first) <<
        " leaked a holder";
    }
  // A race that leaked a slot would leave the table short here.
    std::vector<std::unique_ptr<FakeTransport>> transports;
    std::vector<std::unique_ptr<ManualClock>> clocks;
    std::vector<std::uint8_t> links;
    for (std::uint8_t n = 0; n < R2S_MAX_LINKS; n++) {
      transports.emplace_back(new FakeTransport);
      clocks.emplace_back(new ManualClock);
      links.push_back(attach_core_port(*transports.back(), *clocks.back()));
    }
    for (const std::uint8_t link : links) {
      detach_core_port(link);
    }
}

// A transport that counts the reads the seam serves, so the buffering test
// below tells one transport read from one framer byte.
class CountingTransport final : public Transport
{
public:
  explicit CountingTransport(FakeTransport & inner)
  : inner_(inner)
  {
  }
  IoResult read(std::uint8_t *buffer, std::size_t capacity) override
  {
    ++reads_;
    return inner_.read(buffer, capacity);
  }
  IoResult write(const std::uint8_t *data, std::size_t size) override
  {
    return inner_.write(data, size);
  }
  void close() override
  {
    inner_.close();
  }
  int native_handle() const override
  {
    return inner_.native_handle();
  }
  std::size_t reads_ = 0;

private:
  FakeTransport & inner_;
};

// The framer asks for one byte at a time, so an unbuffered seam pays one
// transport read per byte. The seam buffers one transport read into many
// framer bytes instead: 4 KB of line noise costs about ten reads, not four
// thousand, and every byte still reaches the framer in order.
TEST(CorePortBuffering, ServesManySmallReadsFromOneTransportRead)
{
    FakeTransport inner;
    CountingTransport transport(inner);
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    inner.script_read(std::vector<std::uint8_t>(4096u, 0x11u));

    std::uint8_t byte = 0;
    std::size_t bytes = 0;
    for (std::size_t i = 0; i < 4096u; ++i) {
    if (r2s_port_read_link(link, &byte, 1u) != 1u) {
      break;
    }
    EXPECT_EQ(byte, 0x11u) << "byte " << i << " keeps the line order";
    ++bytes;
    }
    EXPECT_EQ(bytes, 4096u) << "every scripted byte is served";
    EXPECT_LE(transport.reads_, 10u) << "4 KB costs about ten reads, not one per byte";

    detach_core_port(link);
}

// A read bigger than the stash chunk bypasses it: the seam hands the
// caller's buffer straight to the transport instead of copying a large
// frame through the stash.
TEST(CorePortBuffering, ServesALargeReadWithoutTheStash)
{
    FakeTransport inner;
    CountingTransport transport(inner);
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    std::vector<std::uint8_t> bytes(5000u, 0u);
    for (std::size_t i = 0; i < bytes.size(); ++i) {
    bytes[i] = static_cast<std::uint8_t>(i & 0xFFu);
    }
    inner.script_read(bytes);

    std::vector<std::uint8_t> buffer(5000u, 0xAAu);
    EXPECT_EQ(r2s_port_read_link(link, buffer.data(), 5000u), 5000u);
    EXPECT_EQ(buffer, bytes) << "the bypass copies every byte in order";
    EXPECT_EQ(transport.reads_, 1u) << "one transport read serves the whole call";

    detach_core_port(link);
}

// A drain that ends exactly on the stash end serves no byte past it: the
// count tells a short frame from a whole one.
TEST(CorePortBuffering, StashDrainServesExactlyTheStagedBytes)
{
    FakeTransport transport;
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    transport.script_read(std::vector<std::uint8_t>{0x11, 0x22, 0x33, 0x44, 0x55});
    std::uint8_t buffer[10]{};

    EXPECT_EQ(r2s_port_read_link(link, buffer, 2u), 2u);
    EXPECT_EQ(r2s_port_read_link(link, buffer, sizeof buffer), 3u)
      << "only the three stashed bytes follow the first two";

    detach_core_port(link);
}

// Draining the stash forgets it: served bytes never come back on the next
// refill, so a frame is never read twice.
TEST(CorePortBuffering, StashResetForgetsServedBytes)
{
    FakeTransport transport;
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    transport.script_read(std::vector<std::uint8_t>{0x11, 0x22, 0x33, 0x44, 0x55});
    transport.script_read(std::vector<std::uint8_t>{0x66, 0x77, 0x88, 0x99});
    transport.script_read(std::vector<std::uint8_t>{0xAA, 0xBB});
    std::uint8_t buffer[10]{};

    EXPECT_EQ(r2s_port_read_link(link, buffer, 2u), 2u);
    EXPECT_EQ(r2s_port_read_link(link, buffer, sizeof buffer), 7u);
    EXPECT_EQ(r2s_port_read_link(link, buffer, 2u), 2u);
    EXPECT_EQ(buffer[0u], 0xAAu) << "served bytes never come back";
    EXPECT_EQ(buffer[1u], 0xBBu);

    detach_core_port(link);
}

// A refill after a partial serve counts only fresh bytes: the want covers
// the gap to the caller's maximum, no more.
TEST(CorePortBuffering, StashRefillCountsOnlyFreshBytes)
{
    FakeTransport transport;
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    transport.script_read(std::vector<std::uint8_t>{0x11, 0x22, 0x33, 0x44, 0x55});
    transport.script_read(
      std::vector<std::uint8_t>{0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF});
    std::uint8_t buffer[16]{};

    EXPECT_EQ(r2s_port_read_link(link, buffer, 2u), 2u);
    EXPECT_EQ(r2s_port_read_link(link, buffer, 10u), 10u) << "three stashed plus seven fresh";

    detach_core_port(link);
}

// A bypass after a partial serve lands past the served bytes: the
// transport writes where the stash left off, never before the buffer.
TEST(CorePortBuffering, BypassAfterAPartialServeWritesInBounds)
{
    FakeTransport transport;
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    std::vector<std::uint8_t> first(5000u, 0u);
    for (std::size_t i = 0; i < first.size(); ++i) {
    first[i] = static_cast<std::uint8_t>(i & 0xFFu);
    }
    std::vector<std::uint8_t> second(5000u, 0u);
    for (std::size_t i = 0; i < second.size(); ++i) {
    second[i] = static_cast<std::uint8_t>(0xFFu - (i & 0xFFu));
    }
    transport.script_read(first);
    transport.script_read(second);
    std::vector<std::uint8_t> buffer(9000u, 0xAAu);

    EXPECT_EQ(r2s_port_read_link(link, buffer.data(), 900u), 900u);
    EXPECT_EQ(r2s_port_read_link(link, buffer.data(), 9000u), 4100u);
    for (std::size_t i = 0; i < 3196u; ++i) {
    EXPECT_EQ(buffer[i], first[900u + i]) << "stashed byte " << i << " keeps its place";
    }
    for (std::size_t i = 0; i < 904u; ++i) {
    EXPECT_EQ(buffer[3196u + i], first[4096u + i]) << "fresh byte " << i << " follows";
    }

    detach_core_port(link);
}

// Past one stash chunk the stream keeps the line order: every byte still
// matches the scripted pattern, so a drained stash never re-serves old bytes.
TEST(CorePortBuffering, ServesPatternedBytesPastOneChunk)
{
    FakeTransport inner;
    CountingTransport transport(inner);
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    std::vector<std::uint8_t> bytes(5000u, 0u);
    for (std::size_t i = 0; i < bytes.size(); ++i) {
    bytes[i] = static_cast<std::uint8_t>(i & 0xFFu);
    }
    inner.script_read(bytes);

    for (std::size_t i = 0; i < bytes.size(); ++i) {
    std::uint8_t byte = 0;
    ASSERT_EQ(r2s_port_read_link(link, &byte, 1u), 1u) << "byte " << i;
    EXPECT_EQ(byte, static_cast<std::uint8_t>(i & 0xFFu)) << "byte " << i;
    }

    detach_core_port(link);
}

// A large read after a partial drain takes at most what was asked for: the
// stash serves its remainder first, and the refill counts only the missing
// bytes instead of adding the served ones back on.
TEST(CorePortBuffering, LargeReadAfterAPartialDrainTakesAtMostMax)
{
    FakeTransport inner;
    CountingTransport transport(inner);
    ManualClock clock;
    const std::uint8_t link = attach_core_port(transport, clock);
    std::vector<std::uint8_t> bytes(13000u, 0u);
    for (std::size_t i = 0; i < bytes.size(); ++i) {
    bytes[i] = static_cast<std::uint8_t>(i & 0xFFu);
    }
    inner.script_read(bytes);

    std::uint8_t head[100]{};
    EXPECT_EQ(r2s_port_read_link(link, head, sizeof head), 100u);
    std::vector<std::uint8_t> buffer(13000u, 0xAAu);
    EXPECT_EQ(r2s_port_read_link(link, buffer.data(), 5000u), 5000u);
    for (std::size_t i = 0; i < 5000u; ++i) {
    EXPECT_EQ(buffer[i], static_cast<std::uint8_t>((100u + i) & 0xFFu)) << "byte " << i;
    }

    detach_core_port(link);
}

// A read bigger than the stash chunk bypasses it: the seam hands the
// caller's buffer straight to the transport instead of copying a large
// frame through the stash.
// A large read reports the link fault the same way a small one does: a
// hung-up or failing port marks only its own slot, and an empty one stays
// quiet without a fault.
TEST(CorePortBuffering, FaultsALargeReadLikeASmallOne)
{
    FakeTransport hung_up;
    FakeTransport failing;
    FakeTransport quiet;
    ManualClock clock;
    const std::uint8_t hung_link = attach_core_port(hung_up, clock);
    const std::uint8_t failing_link = attach_core_port(failing, clock);
    const std::uint8_t quiet_link = attach_core_port(quiet, clock);
    hung_up.close();
    failing.script_read(IoStatus::kError);
    std::uint8_t buffer[5000]{};

    EXPECT_EQ(r2s_port_read_link(hung_link, buffer, sizeof buffer), 0u);
    EXPECT_TRUE(link_faulted(hung_link)) << "a hung-up link faults";
    EXPECT_EQ(r2s_port_read_link(failing_link, buffer, sizeof buffer), 0u);
    EXPECT_TRUE(link_faulted(failing_link)) << "a failing link faults";
    EXPECT_EQ(r2s_port_read_link(quiet_link, buffer, sizeof buffer), 0u);
    EXPECT_FALSE(link_faulted(quiet_link)) << "an empty link stays quiet";

    detach_core_port(hung_link);
    detach_core_port(failing_link);
    detach_core_port(quiet_link);
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

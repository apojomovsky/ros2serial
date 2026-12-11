// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The host-to-MCU pacer: keep-latest, per-topic rates, the global bandwidth
// budget, round-robin service and bounded queues (spec/protocol.md, 8.4).
// covers: SES-18, SES-26, SES-27, SES-28, SES-29, SES-30, SES-32, SES-36
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <utility>
#include <vector>

#include "r2s_bridge/scheduler.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

using ns = std::chrono::nanoseconds;
struct Capture
{
  std::vector<std::pair<std::uint8_t, std::vector<std::uint8_t>>> sent;
  bool refuse = false;
  std::vector<std::uint8_t> attempted;
  bool operator()(std::uint8_t id, const std::vector<std::uint8_t> & payload)
  {
    attempted.push_back(id);
    if (refuse) {
      return false;
    }
    sent.emplace_back(id, payload);
    return true;
  }
};

SchedulerTopic queued_topic(std::uint8_t id)
{
  SchedulerTopic topic;
  topic.topic_id = id;
  topic.keep_latest = false;
  topic.rate_hz = 0.0;
  topic.queue_bound = 10;
  return topic;
}

TEST(SchedulerKeepLatest, KeepsOnlyTheNewest)
{
    Scheduler scheduler;
    SchedulerTopic topic;
    topic.topic_id = 16;
    topic.keep_latest = true;
    topic.queue_bound = 1;
    scheduler.configure({topic}, 1e9);
    scheduler.submit(16, {0x01});
    scheduler.submit(16, {0x02});
    scheduler.submit(16, {0x03});
    EXPECT_EQ(scheduler.queued(16), 1u);
    EXPECT_EQ(scheduler.dropped(16), 2u) << "both replacements are dropped and counted";
    Capture capture;
    scheduler.poll(ns(0), std::ref(capture));
    ASSERT_EQ(capture.sent.size(), 1u);
    EXPECT_EQ(capture.sent[0].first, 16u);
    EXPECT_EQ(capture.sent[0].second, (std::vector<std::uint8_t>{0x03}));
}

TEST(SchedulerRate, SpacesFrames)
{
    Scheduler scheduler;
    SchedulerTopic topic = queued_topic(16);
    topic.rate_hz = 1.0;
    scheduler.configure({topic}, 1e9);
    scheduler.submit(16, {0x0A});
    scheduler.submit(16, {0x0B});

    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 1u) << "the first frame goes out at once";
    EXPECT_EQ(first.sent[0].second, (std::vector<std::uint8_t>{0x0A}));

    Capture blocked;
    scheduler.poll(ns(0), std::ref(blocked));
    EXPECT_TRUE(blocked.sent.empty()) << "the second frame waits out its second";

    Capture paced;
    scheduler.poll(ns(1'000'000'000), std::ref(paced));
    ASSERT_EQ(paced.sent.size(), 1u);
    EXPECT_EQ(paced.sent[0].second, (std::vector<std::uint8_t>{0x0B}));
}

TEST(SchedulerBudget, CapsBytesPerSecond)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16), queued_topic(17)}, 10.0);
  // Four packed bytes ride in ten wire bytes, the whole budget for a second.
    scheduler.submit(16, {0x01, 0x02, 0x03, 0x04});
    scheduler.submit(17, {0x05, 0x06, 0x07, 0x08});

    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 1u) << "the budget fits one frame";
    EXPECT_EQ(first.sent[0].first, 16u);

    Capture starved;
    scheduler.poll(ns(0), std::ref(starved));
    EXPECT_TRUE(starved.sent.empty()) << "no byte left for the second topic";

    Capture refilled;
    scheduler.poll(ns(1'000'000'000), std::ref(refilled));
    ASSERT_EQ(refilled.sent.size(), 1u);
    EXPECT_EQ(refilled.sent[0].first, 17u);
}

TEST(SchedulerBudget, BurstCarriesOneLargeFrame)
{
    Scheduler scheduler;
  // A 10 byte per second budget with room for one 30 byte burst: three ten
  // byte frames go out at once, the fourth waits for the refill.
    scheduler.configure({queued_topic(16), queued_topic(17), queued_topic(18)}, 10.0, 30.0);
    scheduler.submit(16, {0x01, 0x02, 0x03, 0x04});
    scheduler.submit(17, {0x05, 0x06, 0x07, 0x08});
    scheduler.submit(18, {0x09, 0x0A, 0x0B, 0x0C});

    Capture burst;
    scheduler.poll(ns(0), std::ref(burst));
    ASSERT_EQ(burst.sent.size(), 3u) << "the burst carries the whole round";

    scheduler.submit(16, {0x0D, 0x0E, 0x0F, 0x10});
    Capture starved;
    scheduler.poll(ns(0), std::ref(starved));
    EXPECT_TRUE(starved.sent.empty()) << "the burst is spent, the refill is not due";

    Capture refilled;
    scheduler.poll(ns(2'000'000'000), std::ref(refilled));
    ASSERT_EQ(refilled.sent.size(), 1u);
    EXPECT_EQ(refilled.sent[0].first, 16u);
}

TEST(SchedulerBudget, RefreshesTheBurst)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 10.0, 30.0);
    EXPECT_THROW(scheduler.set_max_burst(-1.0), std::invalid_argument);
    scheduler.submit(16, {0x01, 0x02, 0x03, 0x04});
    Capture sent;
    scheduler.poll(ns(0), std::ref(sent));
    ASSERT_EQ(sent.sent.size(), 1u) << "the burst carries the frame";
    scheduler.set_max_burst(5.0);
    scheduler.submit(16, {0x05, 0x06, 0x07, 0x08});
    Capture shrunk;
    scheduler.poll(ns(0), std::ref(shrunk));
    ASSERT_EQ(shrunk.sent.size(), 1u) << "ten bytes still fit ten bytes";
    scheduler.submit(16, {0x09, 0x0A, 0x0B, 0x0C});
    Capture blocked;
    scheduler.poll(ns(0), std::ref(blocked));
    EXPECT_TRUE(blocked.sent.empty()) << "the shrunk bucket holds no second frame";
}

TEST(SchedulerBackpressure, StopsThePassOnRefusal)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16), queued_topic(17)}, 1e9);
    scheduler.submit(16, {0x01});
    scheduler.submit(17, {0x02});

    Capture refusing;
    refusing.refuse = true;
    scheduler.poll(ns(0), std::ref(refusing));
    EXPECT_EQ(refusing.attempted,
    (std::vector<std::uint8_t>{16u})) << "the pass stops at the first refusal";
    EXPECT_EQ(scheduler.queued(16), 1u) << "the refused frame stays queued";

    Capture sent;
    scheduler.poll(ns(0), std::ref(sent));
    ASSERT_EQ(sent.sent.size(), 2u);
    EXPECT_EQ(sent.sent[0].first, 16u);
    EXPECT_EQ(sent.sent[1].first, 17u);
}

TEST(SchedulerBound, MatchesTheWireRule)
{
  // A packed payload rides with its topic id, seq and CRC: four more
  // bytes before the rCOBS code bytes and the delimiter.
    EXPECT_EQ(Scheduler::encoded_frame_bound(0), 6u);
    EXPECT_EQ(Scheduler::encoded_frame_bound(4), 10u);
    EXPECT_EQ(Scheduler::encoded_frame_bound(254), 261u);
    EXPECT_EQ(Scheduler::encoded_frame_bound(255), 262u);
}

TEST(SchedulerRoundRobin, ServesTopicsInTurn)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16), queued_topic(17), queued_topic(18)}, 1e9);
    scheduler.submit(17, {0x11});
    scheduler.submit(18, {0x12});
    scheduler.submit(16, {0x10});

    Capture pass;
    scheduler.poll(ns(0), std::ref(pass));
    ASSERT_EQ(pass.sent.size(), 3u) << "one frame per topic in a pass";
    EXPECT_EQ(pass.sent[0].first, 16u);
    EXPECT_EQ(pass.sent[1].first, 17u);
    EXPECT_EQ(pass.sent[2].first, 18u);

    scheduler.submit(16, {0x20});
    scheduler.submit(17, {0x21});
    scheduler.submit(18, {0x22});
    Capture next;
    scheduler.poll(ns(0), std::ref(next));
    ASSERT_EQ(next.sent.size(), 3u) << "the next pass serves every topic too";
    EXPECT_EQ(next.sent[0].first, 16u) << "the cursor resumes after the topic that sent last";
    EXPECT_EQ(next.sent[1].first, 17u);
    EXPECT_EQ(next.sent[2].first, 18u);

    scheduler.submit(16, {0x20});
    Capture wrapped;
    scheduler.poll(ns(0), std::ref(wrapped));
    ASSERT_EQ(wrapped.sent.size(), 1u) << "the cursor wrapped and still serves";
    EXPECT_EQ(wrapped.sent[0].first, 16u);
}

TEST(SchedulerConfig, RejectsANegativeRate)
{
    Scheduler scheduler;
    SchedulerTopic topic = queued_topic(16);
    topic.rate_hz = -1.0;
    EXPECT_THROW(scheduler.configure({topic}, 1e9), std::invalid_argument);
}

TEST(SchedulerSubmit, CountsNothingForAnUnknownTopic)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 1e9);
    scheduler.submit(17, {0x01});
    EXPECT_EQ(scheduler.queued(99u), 0u);
    EXPECT_EQ(scheduler.dropped(99u), 0u);
}

TEST(SchedulerQueue, DropsOldestPastBound)
{
    Scheduler scheduler;
    SchedulerTopic topic = queued_topic(16);
    topic.queue_bound = 2;
    scheduler.configure({topic}, 1e9);
    scheduler.submit(16, {0x0A});
    scheduler.submit(16, {0x0B});
    scheduler.submit(16, {0x0C});
    EXPECT_EQ(scheduler.dropped(16), 1u);
    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 1u) << "one frame per topic per pass";
    EXPECT_EQ(first.sent[0].second, (std::vector<std::uint8_t>{0x0B}));

    Capture second;
    scheduler.poll(ns(0), std::ref(second));
    ASSERT_EQ(second.sent.size(), 1u);
    EXPECT_EQ(second.sent[0].second, (std::vector<std::uint8_t>{0x0C}));
}

TEST(SchedulerConfig, RejectsANegativeBudget)
{
    Scheduler scheduler;
    EXPECT_THROW(scheduler.configure({queued_topic(16)}, -1.0), std::invalid_argument);
}

TEST(SchedulerConfig, RejectsANegativeBurstAlone)
{
    Scheduler scheduler;
    EXPECT_THROW(scheduler.configure({queued_topic(16)}, 1e9, -1.0), std::invalid_argument);
}

TEST(SchedulerConfig, SendsNothingWithoutABudget)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 0.0, 30.0);
    scheduler.submit(16, {0x01});
    Capture capture;
    scheduler.poll(ns(0), std::ref(capture));
    EXPECT_TRUE(capture.sent.empty()) << "no budget means no frame";
}

TEST(SchedulerPoll, IdlesWithoutTopics)
{
    Scheduler scheduler;
    Capture capture;
    scheduler.poll(ns(0), std::ref(capture));
    EXPECT_TRUE(capture.sent.empty());
    EXPECT_TRUE(capture.attempted.empty());
}

TEST(SchedulerSubmit, TreatsAZeroBoundAsOne)
{
    Scheduler scheduler;
    SchedulerTopic topic = queued_topic(16);
    topic.queue_bound = 0;
    scheduler.configure({topic}, 1e9);
    scheduler.submit(16, {0x01});
    scheduler.submit(16, {0x02});
    EXPECT_EQ(scheduler.queued(16), 1u);
    EXPECT_EQ(scheduler.dropped(16), 1u);
}

TEST(SchedulerSubmit, IgnoresAnUnknownTopic)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 1e9);
    scheduler.submit(17, {0x01});
    Capture capture;
    scheduler.poll(ns(0), std::ref(capture));
    EXPECT_TRUE(capture.sent.empty());
}

TEST(SchedulerSend, StopsThePassWhenTheLinkRefusesAFrame)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 1e9);
    scheduler.submit(16, {0x01});
    scheduler.submit(16, {0x02});
    Capture wedged;
    wedged.refuse = true;
    scheduler.poll(ns(0), std::ref(wedged));
    EXPECT_EQ(wedged.attempted.size(), 1u) << "the pass stops at the first refusal";
    EXPECT_EQ(scheduler.queued(16), 2u) << "refused frames stay queued for the next pass";
    Capture open;
    scheduler.poll(ns(0), std::ref(open));
    EXPECT_EQ(open.sent.size(), 1u) << "the next pass resends from the head";
    EXPECT_EQ(scheduler.queued(16), 1u);
}

TEST(SchedulerAddTopic, JoinsWithoutClearingQueues)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 1e9);
    scheduler.submit(16, {0x01});
    scheduler.add_topic(queued_topic(17));
    scheduler.submit(17, {0x02});
    EXPECT_EQ(scheduler.queued(16), 1u) << "the existing queue survives the repair";
    EXPECT_EQ(scheduler.queued(17), 1u) << "the healed topic queues at once";
    scheduler.add_topic(queued_topic(16));
    EXPECT_EQ(scheduler.queued(16), 1u) << "a known id stays as it is";
    Capture capture;
    scheduler.poll(ns(0), std::ref(capture));
    ASSERT_EQ(capture.sent.size(), 2u);
}

TEST(SchedulerAddTopic, RejectsANegativeRate)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 1e9);
    SchedulerTopic bad = queued_topic(17);
    bad.rate_hz = -1.0;
    EXPECT_THROW(scheduler.add_topic(bad), std::invalid_argument);
}

// The pacer's next wakeup: an empty pacer never wakes, a queued frame is
// due at once, and a spent permit or budget names its refill. The bridge
// arms its one-shot timer for the earliest of these.
// covers: SES-27, SES-28
TEST(SchedulerDeadline, EmptyReportsNothing)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 1e9);
    EXPECT_FALSE(scheduler.next_deadline(ns(0)).has_value());
}

// covers: SES-27, SES-28
TEST(SchedulerDeadline, QueuedFrameIsDueAtOnce)
{
    Scheduler scheduler;
    SchedulerTopic topic = queued_topic(16);
    topic.rate_hz = 4.0;
    scheduler.configure({topic}, 1e9);
    scheduler.submit(16, {0x01});
    // No poll ran yet, so the permit is still whole: the frame is due now.
    EXPECT_EQ(scheduler.next_deadline(ns(0)), ns(0));
}

// covers: SES-27
TEST(SchedulerDeadline, EarliestOfTwoPermitsWins)
{
    Scheduler scheduler;
    SchedulerTopic slow = queued_topic(16);
    slow.rate_hz = 1.0;
    SchedulerTopic fast = queued_topic(17);
    fast.rate_hz = 4.0;
    scheduler.configure({slow, fast}, 1e9);
    scheduler.submit(16, {0x0A});
    scheduler.submit(16, {0x0C});
    scheduler.submit(17, {0x0B});
    scheduler.submit(17, {0x0D});
    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 2u);
    EXPECT_EQ(scheduler.next_deadline(ns(0)), ns(250'000'000));
    Capture second;
    scheduler.poll(ns(250'000'000), std::ref(second));
    ASSERT_EQ(second.sent.size(), 1u);
    EXPECT_EQ(second.sent[0].first, 17u);
}

// covers: SES-27
TEST(SchedulerDeadline, LaterPermitDoesNotMoveTheDeadline)
{
    Scheduler scheduler;
    SchedulerTopic fast = queued_topic(16);
    fast.rate_hz = 4.0;
    SchedulerTopic slow = queued_topic(17);
    slow.rate_hz = 1.0;
    scheduler.configure({fast, slow}, 1e9);
    scheduler.submit(16, {0x0A});
    scheduler.submit(16, {0x0B});
    scheduler.submit(17, {0x0C});
    scheduler.submit(17, {0x0D});
    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 2u);
    EXPECT_EQ(scheduler.next_deadline(ns(0)), ns(250'000'000))
        << "the earlier permit wins";
}

// covers: SES-29
TEST(SchedulerRoundRobin, WrapsTheCursorOverTwoPasses)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16), queued_topic(17), queued_topic(18)}, 1e9);
    for (const std::uint8_t id : {16u, 17u, 18u, 16u, 17u, 18u}) {
    scheduler.submit(id, {id});
    }

    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 3u);
    EXPECT_EQ(first.sent[0].first, 16u);
    EXPECT_EQ(first.sent[1].first, 17u);
    EXPECT_EQ(first.sent[2].first, 18u);

  // The cursor wrapped past the last topic, so the next pass serves the
  // first one again instead of resuming mid-round.
    Capture second;
    scheduler.poll(ns(0), std::ref(second));
    ASSERT_EQ(second.sent.size(), 3u);
    EXPECT_EQ(second.sent[0].first, 16u);
    EXPECT_EQ(second.sent[1].first, 17u);
    EXPECT_EQ(second.sent[2].first, 18u);
}

// covers: SES-27
TEST(SchedulerDeadline, RateLimitReportsTheNextPermit)
{
    Scheduler scheduler;
    SchedulerTopic topic = queued_topic(16);
    topic.rate_hz = 4.0;
    scheduler.configure({topic}, 1e9);
    scheduler.submit(16, {0x0A});
    scheduler.submit(16, {0x0B});
    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 1u);
    EXPECT_EQ(scheduler.next_deadline(ns(0)), ns(250'000'000))
        << "the spent 4 Hz permit refills in 250 ms";
    EXPECT_EQ(scheduler.next_deadline(ns(100'000'000)), ns(250'000'000))
        << "the deadline is absolute, not a delay";
    Capture second;
    scheduler.poll(ns(250'000'000), std::ref(second));
    ASSERT_EQ(second.sent.size(), 1u) << "the second frame leaves on its permit";
    EXPECT_FALSE(scheduler.next_deadline(ns(250'000'000)).has_value());
}

// covers: SES-28
TEST(SchedulerDeadline, BudgetReportsTheRefill)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16), queued_topic(17)}, 10.0);
    scheduler.submit(16, {0x01, 0x02, 0x03, 0x04});
    scheduler.submit(17, {0x05, 0x06, 0x07, 0x08});
    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 1u);
    EXPECT_EQ(scheduler.next_deadline(ns(0)), ns(1'000'000'000))
        << "one ten-byte frame spent the ten-byte budget";
    Capture refilled;
    scheduler.poll(ns(1'000'000'000), std::ref(refilled));
    ASSERT_EQ(refilled.sent.size(), 1u);
}

// covers: SES-28
TEST(SchedulerDeadline, PartialBudgetNamesTheRefill)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 15.0);
  // A four-byte payload rides in ten wire bytes, so the first frame leaves
  // five of fifteen bytes behind: the second waits out the other ten.
    scheduler.submit(16, {0x01, 0x02, 0x03, 0x04});
    scheduler.submit(16, {0x05, 0x06, 0x07, 0x08});
    Capture first;
    scheduler.poll(ns(0), std::ref(first));
    ASSERT_EQ(first.sent.size(), 1u);
    EXPECT_EQ(scheduler.next_deadline(ns(0)), ns(333333333))
        << "ten missing bytes at fifteen bytes a second";
    Capture refilled;
    scheduler.poll(ns(500000000), std::ref(refilled));
    ASSERT_EQ(refilled.sent.size(), 1u) << "the refill covers the missing bytes";
    EXPECT_FALSE(scheduler.next_deadline(ns(500000000)).has_value());
}

// covers: SES-28
TEST(SchedulerDeadline, ZeroBudgetNeverComesDue)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16)}, 0.0);
    scheduler.submit(16, {0x01});
    Capture capture;
    scheduler.poll(ns(0), std::ref(capture));
    EXPECT_TRUE(capture.sent.empty());
    EXPECT_FALSE(scheduler.next_deadline(ns(0)).has_value())
        << "a frame no refill can ever earn sets no timer";
}

// covers: SES-36
TEST(SchedulerNotConnected, DropsQueuedFramesAndCountsThem)
{
    Scheduler scheduler;
    scheduler.configure({queued_topic(16), queued_topic(17)}, 1e9);
    scheduler.submit(16, {0x01});
    scheduler.submit(16, {0x02});
    scheduler.submit(17, {0x03});
    scheduler.drop_disconnected();
    EXPECT_EQ(scheduler.queued(16), 0u);
    EXPECT_EQ(scheduler.queued(17), 0u);
    EXPECT_EQ(scheduler.not_connected_dropped(16), 2u);
    EXPECT_EQ(scheduler.not_connected_dropped(17), 1u);
    EXPECT_EQ(scheduler.dropped(16), 0u) << "the pacer count stays separate";
    EXPECT_EQ(scheduler.not_connected_dropped(99u), 0u);
    Capture capture;
    scheduler.poll(ns(0), std::ref(capture));
    EXPECT_TRUE(capture.sent.empty()) << "nothing drained stays queued";
    scheduler.submit(16, {0x04});
    scheduler.configure({queued_topic(16)}, 1e9);
    EXPECT_EQ(scheduler.not_connected_dropped(16), 0u) << "a fresh walk restarts the count";
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// One reliable stream alone: the immediate emission with the next rel_seq,
// the retry with the same rel_seq, the give-up with its promotion, the
// receiver that resynchronises across the skipped frames, the pending
// slots that replace in place, and the drop that clears the queues while
// the restart also renumbers.
// covers: REL-2, REL-5, REL-7, REL-8
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "reliable_stream.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

// One params-like payload without its rel_seq byte: the stream inserts the
// rel_seq at index 1 on emission.
std::vector<std::uint8_t> make_payload(std::uint8_t index, std::uint8_t value)
{
  return {0x04u, index, value};
}

std::vector<std::uint8_t> with_rel(std::uint8_t rel, std::uint8_t index, std::uint8_t value)
{
  return {0x04u, rel, index, value};
}

TEST(ReliableStream, SendsTheFirstPayloadImmediatelyWithRelSeqZero)
{
  ReliableStream stream;
  EXPECT_FALSE(stream.outstanding());
  EXPECT_FALSE(stream.deadline_ms().has_value());
  EXPECT_EQ(stream.dropped(), 0u);
  EXPECT_EQ(stream.replaced(), 0u);
  const auto emitted = stream.send(0u, make_payload(0u, 0xAAu), 2000);
  ASSERT_TRUE(emitted.has_value());
  EXPECT_EQ(*emitted, with_rel(0u, 0u, 0xAAu));
  EXPECT_TRUE(stream.outstanding());
  ASSERT_TRUE(stream.deadline_ms().has_value());
  EXPECT_EQ(*stream.deadline_ms(), 2500);
}

TEST(ReliableStream, SendsAPriorityPayloadImmediatelyWhenIdle)
{
  ReliableStream stream;
  const auto emitted = stream.send_priority({0x06u, 0x02u}, 2000);
  ASSERT_TRUE(emitted.has_value());
  EXPECT_EQ(*emitted, (std::vector<std::uint8_t>{0x06u, 0x00u, 0x02u}));
  EXPECT_TRUE(stream.outstanding());
}

TEST(ReliableStream, SendsNothingBeforeItsDeadline)
{
  ReliableStream stream;
  EXPECT_FALSE(stream.poll(1000, true).emit.has_value()) << "an idle stream stays silent";
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 2000).has_value());
  ReliableStream::PollResult early = stream.poll(2499, true);
  EXPECT_FALSE(early.emit.has_value());
  EXPECT_FALSE(early.dropped.has_value());
}

TEST(ReliableStream, RetriesWithTheSameRelSeqAfterItsDeadline)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 2000).has_value());
  ReliableStream::PollResult result = stream.poll(2500, true);
  ASSERT_TRUE(result.emit.has_value());
  EXPECT_EQ(*result.emit, with_rel(0u, 0u, 0xAAu)) << "the retry keeps rel seq 0";
  EXPECT_FALSE(result.dropped.has_value());
  EXPECT_TRUE(stream.outstanding());
  ASSERT_TRUE(stream.deadline_ms().has_value());
  EXPECT_EQ(*stream.deadline_ms(), 3000) << "the retry rearms its own deadline";
}

TEST(ReliableStream, HoldsTheRetryWhileTheLinkIsBlocked)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ReliableStream::PollResult held = stream.poll(500, false);
  EXPECT_FALSE(held.emit.has_value());
  EXPECT_FALSE(held.dropped.has_value());
  // The held retry spends nothing: three retries still follow the hold.
  EXPECT_TRUE(stream.poll(500, true).emit.has_value());
  EXPECT_TRUE(stream.poll(1000, true).emit.has_value());
  EXPECT_TRUE(stream.poll(1500, true).emit.has_value());
  ReliableStream::PollResult result = stream.poll(2000, true);
  EXPECT_TRUE(result.dropped.has_value()) << "the hold never counted as a retry";
}

TEST(ReliableStream, GivesUpAfterThreeRetries)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  for (int retry = 0; retry < 3; ++retry) {
    ReliableStream::PollResult result = stream.poll(500 * (retry + 1), true);
    ASSERT_TRUE(result.emit.has_value()) << "retry " << retry;
    EXPECT_EQ(*result.emit, with_rel(0u, 0u, 0xAAu));
    EXPECT_FALSE(result.dropped.has_value());
  }
  ReliableStream::PollResult result = stream.poll(2000, true);
  ASSERT_TRUE(result.dropped.has_value());
  EXPECT_EQ(*result.dropped, with_rel(0u, 0u, 0xAAu));
  EXPECT_FALSE(result.emit.has_value()) << "nothing follows with no pending payload";
  EXPECT_FALSE(stream.outstanding());
  EXPECT_FALSE(stream.deadline_ms().has_value());
  EXPECT_EQ(stream.dropped(), 1u);
}

TEST(ReliableStream, GivesUpAndPromotesTheNextPending)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xBBu), 0).has_value());
  for (int retry = 0; retry < 3; ++retry) {
    ASSERT_TRUE(stream.poll(500 * (retry + 1), true).emit.has_value());
  }
  ReliableStream::PollResult result = stream.poll(2000, true);
  ASSERT_TRUE(result.dropped.has_value());
  EXPECT_EQ(*result.dropped, with_rel(0u, 0u, 0xAAu));
  ASSERT_TRUE(result.emit.has_value());
  EXPECT_EQ(*result.emit, with_rel(1u, 1u, 0xBBu)) << "the next payload takes a fresh rel seq";
  EXPECT_TRUE(stream.outstanding());
  EXPECT_EQ(stream.dropped(), 1u);
}

TEST(ReliableStream, NumbersNewFramesPastAGiveUp)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  for (int retry = 0; retry < 3; ++retry) {
    ASSERT_TRUE(stream.poll(500 * (retry + 1), true).emit.has_value());
  }
  ASSERT_TRUE(stream.poll(2000, true).dropped.has_value());
  const auto emitted = stream.send(2u, make_payload(2u, 0xCCu), 2500);
  ASSERT_TRUE(emitted.has_value());
  EXPECT_EQ(*emitted, with_rel(1u, 2u, 0xCCu)) << "the numbering never reuses a spent rel seq";
}

TEST(ReliableStream, PromotesPendingInKeyOrder)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(5u, make_payload(5u, 0xBBu), 0).has_value());
  ASSERT_FALSE(stream.send(2u, make_payload(2u, 0xCCu), 0).has_value());
  const auto first = stream.on_ack(0u, 100);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, with_rel(1u, 2u, 0xCCu)) << "the lowest key goes first";
  const auto second = stream.on_ack(1u, 200);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(*second, with_rel(2u, 5u, 0xBBu));
  EXPECT_TRUE(stream.outstanding());
  const auto third = stream.on_ack(2u, 300);
  EXPECT_FALSE(third.has_value()) << "the ack clears the last frame with nothing behind it";
  EXPECT_FALSE(stream.outstanding());
}

TEST(ReliableStream, ReplacesAPendingPayloadForTheSameKey)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xBBu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xCCu), 0).has_value());
  EXPECT_EQ(stream.replaced(), 1u);
  const auto promoted = stream.on_ack(0u, 100);
  ASSERT_TRUE(promoted.has_value());
  EXPECT_EQ(*promoted, with_rel(1u, 1u, 0xCCu)) << "the newest payload for the key wins";
}

TEST(ReliableStream, PromotesPriorityBeforeKeyedPending)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xBBu), 0).has_value());
  ASSERT_FALSE(stream.send_priority({0x06u, 0x02u}, 0).has_value());
  const auto first = stream.on_ack(0u, 100);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(*first, (std::vector<std::uint8_t>{0x06u, 0x01u, 0x02u}));
  const auto second = stream.on_ack(1u, 200);
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(*second, with_rel(2u, 1u, 0xBBu));
}

TEST(ReliableStream, ReplacesAPendingPriority)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send_priority({0x06u, 0x02u}, 0).has_value());
  ASSERT_FALSE(stream.send_priority({0x06u, 0x03u}, 0).has_value());
  EXPECT_EQ(stream.replaced(), 1u);
  const auto promoted = stream.on_ack(0u, 100);
  ASSERT_TRUE(promoted.has_value());
  EXPECT_EQ(*promoted, (std::vector<std::uint8_t>{0x06u, 0x01u, 0x03u}));
}

TEST(ReliableStream, IgnoresAnAckForAnotherRelSeq)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  EXPECT_FALSE(stream.on_ack(3u, 100).has_value());
  EXPECT_TRUE(stream.outstanding()) << "a stranger never clears the outstanding frame";
  ASSERT_TRUE(stream.deadline_ms().has_value());
  EXPECT_EQ(*stream.deadline_ms(), 500);
}

TEST(ReliableStream, IgnoresAnAckWhenNothingIsOutstanding)
{
  ReliableStream stream;
  EXPECT_FALSE(stream.on_ack(0u, 100).has_value());
  EXPECT_FALSE(stream.outstanding());
}

TEST(ReliableStream, IgnoresALateAckAfterAGiveUp)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xBBu), 0).has_value());
  for (int retry = 0; retry < 3; ++retry) {
    ASSERT_TRUE(stream.poll(500 * (retry + 1), true).emit.has_value());
  }
  ReliableStream::PollResult result = stream.poll(2000, true);
  ASSERT_TRUE(result.dropped.has_value());
  ASSERT_TRUE(result.emit.has_value()) << "the pending payload goes out as rel seq 1";
  EXPECT_FALSE(stream.on_ack(0u, 2100).has_value())
    << "the spent rel seq never clears its follower";
  EXPECT_TRUE(stream.outstanding());
  EXPECT_FALSE(stream.on_ack(1u, 2200).has_value());
  EXPECT_FALSE(stream.outstanding());
}

TEST(ReliableStream, AppliesTheFirstFrameWithNoLastApplied)
{
  ReliableStream stream;
  EXPECT_TRUE(stream.should_apply(9u));
  EXPECT_FALSE(stream.should_apply(9u)) << "the repeat is acked but never applied twice";
}

TEST(ReliableStream, AppliesANewRelSeqAcrossAGiveUpGap)
{
  ReliableStream stream;
  EXPECT_TRUE(stream.should_apply(5u));
  EXPECT_FALSE(stream.should_apply(5u));
  EXPECT_TRUE(stream.should_apply(7u)) << "the frames the give-up skipped still apply";
  EXPECT_FALSE(stream.should_apply(7u));
}

TEST(ReliableStream, DropClearsFramesButKeepsTheNumbering)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xBBu), 0).has_value());
  stream.drop();
  EXPECT_FALSE(stream.outstanding());
  EXPECT_FALSE(stream.deadline_ms().has_value());
  const auto emitted = stream.send(1u, make_payload(1u, 0xBBu), 100);
  ASSERT_TRUE(emitted.has_value());
  EXPECT_EQ(*emitted, with_rel(1u, 1u, 0xBBu)) << "a re-handshake restarts the numbering itself";
}

TEST(ReliableStream, RestartForgetsTheLastAppliedAndRestartsTheNumbering)
{
  ReliableStream stream;
  EXPECT_TRUE(stream.should_apply(4u));
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  stream.restart();
  EXPECT_TRUE(stream.should_apply(4u)) << "the next handshake applies its frames anew";
  const auto emitted = stream.send(0u, make_payload(0u, 0xBBu), 100);
  ASSERT_TRUE(emitted.has_value());
  EXPECT_EQ(*emitted, with_rel(0u, 0u, 0xBBu));
  EXPECT_TRUE(stream.outstanding());
}

TEST(ReliableStream, ArmsItsDeadlineOnlyWhileOutstanding)
{
  ReliableStream stream;
  EXPECT_FALSE(stream.deadline_ms().has_value());
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 1000).has_value());
  ASSERT_TRUE(stream.deadline_ms().has_value());
  EXPECT_FALSE(stream.on_ack(0u, 1100).has_value());
  EXPECT_FALSE(stream.deadline_ms().has_value()) << "the ack disarms the timer";
}

// covers: REL-5
TEST(ReliableStream, DropClearsPendingSoANewFramePromotesNothing)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xBBu), 0).has_value());
  stream.drop();
  EXPECT_FALSE(stream.outstanding());
  const auto emitted = stream.send(2u, make_payload(2u, 0xCCu), 100);
  ASSERT_TRUE(emitted.has_value());
  EXPECT_EQ(*emitted, with_rel(1u, 2u, 0xCCu));
  EXPECT_FALSE(stream.on_ack(1u, 200).has_value())
    << "the dropped pending payload never promotes";
}

// covers: REL-5
TEST(ReliableStream, RestartDropsTheOutstandingFrameAndTheQueues)
{
  ReliableStream stream;
  ASSERT_TRUE(stream.send(0u, make_payload(0u, 0xAAu), 0).has_value());
  ASSERT_FALSE(stream.send(1u, make_payload(1u, 0xBBu), 0).has_value());
  ASSERT_FALSE(stream.send_priority({0x06u, 0x02u}, 0).has_value());
  EXPECT_TRUE(stream.should_apply(4u));
  stream.restart();
  EXPECT_FALSE(stream.outstanding());
  EXPECT_TRUE(stream.should_apply(4u)) << "the restart forgot the last applied";
  const auto emitted = stream.send(2u, make_payload(2u, 0xCCu), 100);
  ASSERT_TRUE(emitted.has_value()) << "the restart dropped the outstanding frame";
  EXPECT_EQ(*emitted, with_rel(0u, 2u, 0xCCu));
  EXPECT_FALSE(stream.on_ack(0u, 200).has_value())
    << "neither the pending nor the priority payload survived the restart";
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

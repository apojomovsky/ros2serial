// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// One handshake walk alone: the request per index, the retries, the cap, the
// duplicate check and the index that never wraps.
// covers: SES-44
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "handshake_walk.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

struct Entry
{
  std::uint8_t index = 0;
};

using Walk = HandshakeWalk<Entry>;

TEST(HandshakeWalk, StartsIdleAndRequestsTheOpcodeThenTheIndex)
{
  Walk walk(0x01u, 200, 3);
  EXPECT_FALSE(walk.active());
  walk.start(3u);
  EXPECT_TRUE(walk.active());
  EXPECT_EQ(walk.index(), 0u);
  EXPECT_EQ(walk.request(), (std::vector<std::uint8_t>{0x01u, 0x00u}));
  ASSERT_TRUE(walk.advance());
  EXPECT_EQ(walk.request(), (std::vector<std::uint8_t>{0x01u, 0x01u}));
}

TEST(HandshakeWalk, TimesOutAfterItsTimeoutFromTheSend)
{
  Walk walk(0x01u, 200, 3);
  walk.start(1u);
  walk.sent(1000);
  EXPECT_EQ(walk.deadline_ms(), 1200);
  EXPECT_FALSE(walk.due(1199));
  EXPECT_TRUE(walk.due(1200));
}

TEST(HandshakeWalk, RetriesRunOutAfterTheConfiguredCount)
{
  Walk walk(0x01u, 200, 3);
  walk.start(2u);
  EXPECT_TRUE(walk.retry());
  EXPECT_TRUE(walk.retry());
  EXPECT_TRUE(walk.retry());
  EXPECT_FALSE(walk.retry());
  EXPECT_FALSE(walk.retry());
}

TEST(HandshakeWalk, AnAdvanceGivesTheNextIndexFreshRetries)
{
  Walk walk(0x01u, 200, 1);
  walk.start(3u);
  EXPECT_TRUE(walk.retry());
  EXPECT_FALSE(walk.retry());
  ASSERT_TRUE(walk.advance());
  EXPECT_TRUE(walk.retry());
}

TEST(HandshakeWalk, AStartGivesFreshRetriesAndIndexZero)
{
  Walk walk(0x01u, 200, 1);
  walk.start(3u);
  ASSERT_TRUE(walk.advance());
  EXPECT_TRUE(walk.retry());
  walk.start(3u);
  EXPECT_EQ(walk.index(), 0u);
  EXPECT_TRUE(walk.retry());
}

TEST(HandshakeWalk, AStartAfterSpentRetriesAllowsResendsAgain)
{
  Walk walk(0x01u, 200, 2);
  walk.start(3u);
  EXPECT_TRUE(walk.retry());
  EXPECT_TRUE(walk.retry());
  ASSERT_FALSE(walk.retry());
  walk.stop();
  walk.start(3u);
  EXPECT_TRUE(walk.retry());
}

TEST(HandshakeWalk, TheAnnouncedCountEndsTheWalk)
{
  Walk walk(0x01u, 200, 3);
  walk.start(2u);
  EXPECT_TRUE(walk.pending());
  EXPECT_TRUE(walk.advance());
  EXPECT_FALSE(walk.advance());
  EXPECT_FALSE(walk.pending());
}

TEST(HandshakeWalk, AnEmptyTableHasNothingPending)
{
  Walk walk(0x01u, 200, 3);
  walk.start(0u);
  EXPECT_FALSE(walk.pending());
}

TEST(HandshakeWalk, TheCapIsReachedAtItsCount)
{
  Walk walk(0x01u, 200, 3);
  walk.start(5u, 2u);
  EXPECT_FALSE(walk.full());
  walk.collected.push_back(Entry{0u});
  EXPECT_FALSE(walk.full());
  walk.collected.push_back(Entry{1u});
  EXPECT_TRUE(walk.full());
}

TEST(HandshakeWalk, NoCapNeverFills)
{
  Walk walk(0x01u, 200, 3);
  walk.start(255u);
  for (int i = 0; i < 255; ++i) {
    walk.collected.push_back(Entry{static_cast<std::uint8_t>(i)});
  }
  EXPECT_FALSE(walk.full());
}

TEST(HandshakeWalk, ACollectedIndexIsSeenAndOthersAreNot)
{
  Walk walk(0x01u, 200, 3);
  walk.start(4u);
  walk.collected.push_back(Entry{0u});
  walk.collected.push_back(Entry{2u});
  EXPECT_TRUE(walk.seen(0u));
  EXPECT_TRUE(walk.seen(2u));
  EXPECT_FALSE(walk.seen(1u));
  EXPECT_FALSE(walk.seen(3u));
}

TEST(HandshakeWalk, TheIndexNeverWrapsPastTheLastOne)
{
  Walk walk(0x01u, 200, 3);
  walk.start(255u);
  for (int i = 0; i < 254; ++i) {
    ASSERT_TRUE(walk.advance());
  }
  EXPECT_EQ(walk.index(), 254u);
  EXPECT_FALSE(walk.advance());
  EXPECT_EQ(walk.index(), 255u);
  EXPECT_FALSE(walk.advance());
  EXPECT_EQ(walk.index(), 255u);
  EXPECT_FALSE(walk.pending());
}

TEST(HandshakeWalk, StopKeepsTheEntriesAndClearDropsThem)
{
  Walk walk(0x01u, 200, 3);
  walk.start(2u);
  walk.collected.push_back(Entry{0u});
  walk.stop();
  EXPECT_FALSE(walk.active());
  EXPECT_EQ(walk.collected.size(), 1u);
  walk.start(2u);
  EXPECT_EQ(walk.collected.size(), 1u);
  walk.clear();
  EXPECT_TRUE(walk.collected.empty());
}

TEST(HandshakeWalk, RewindReturnsToIndexZeroWithoutStarting)
{
  Walk walk(0x01u, 200, 1);
  walk.start(3u);
  ASSERT_TRUE(walk.advance());
  EXPECT_TRUE(walk.retry());
  walk.stop();
  walk.rewind();
  EXPECT_FALSE(walk.active());
  EXPECT_EQ(walk.index(), 0u);
  EXPECT_TRUE(walk.retry());
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

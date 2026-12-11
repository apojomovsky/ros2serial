// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The host time-sync estimator: offset from the lowest round trip samples,
// drift from a linear fit, corrections the MCU can anchor r2s_now() to.
// covers: SES-24, SES-25
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "r2s_bridge/time_sync.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

constexpr std::uint32_t kTickHz = 1000000u;
constexpr std::int64_t kTickNs = 1000;
// A correction moves by more than this to count as moved (SES-25).
constexpr std::int64_t kMoveNs = 100000;
// The scenario bound e2e checks end to end: corrected MCU time stays inside.
constexpr std::int64_t kScenarioBoundNs = 1000000;

// A drifting MCU on a symmetric link: the tick advances (1 + drift) per
// steady nanosecond, ROS trails steady by a fixed skew, every PONG takes the
// same round trip on the wire.
struct SimMcu
{
  double drift = 0.0;
  std::int64_t skew_ns = 0;
  // The ROS clock's own rate error: its nanoseconds per steady nanosecond
  // minus one, for the sim-time case where ROS and steady disagree.
  double ros_drift = 0.0;
  std::int64_t rtt_ns = 2000000;

  std::uint32_t tick_at(std::int64_t steady_ns) const
  {
    return static_cast<std::uint32_t>(std::llround(steady_ns / kTickNs * (1.0 + drift)));
  }

  std::int64_t ros_at(std::int64_t steady_ns) const
  {
    return static_cast<std::int64_t>(std::llround(steady_ns * (1.0 + ros_drift))) + skew_ns;
  }

  // One PONG answered at steady_ns, fed straight into the estimator. The
  // tick is stamped at the arrival, halfway through the round trip.
  void sample(TimeSync & sync, std::int64_t steady_ns) const
  {
    sync.add_sample(steady_ns, steady_ns + rtt_ns, ros_at(steady_ns + rtt_ns),
                        tick_at(steady_ns + rtt_ns / 2));
  }

  std::int64_t true_ros(std::uint32_t tick) const
  {
    return static_cast<std::int64_t>(std::llround(tick * kTickNs / (1.0 + drift) *
           (1.0 + ros_drift))) +
           skew_ns;
  }
};

// The section 7.2 arithmetic, mirroring r2s_gen.reference.time.compute: the
// ROS time the MCU reads under a correction, or false past the anchor.
// The correction as one nanosecond count, for the estimate checks.
std::int64_t ros_ns_of(const TimeCorrection & correction)
{
  return static_cast<std::int64_t>(correction.sec) * 1000000000 + correction.nanosec;
}

bool mcu_time(const TimeCorrection & c, std::uint32_t tick, std::int64_t & sec, std::int64_t & nsec)
{
  const std::uint32_t k = kTickHz / 1000u;
  const std::uint32_t e = tick - c.tick0;
  const std::uint32_t ms = e / k;
  if (ms > 10000u) {
    return false;
  }
  const std::uint32_t p = 1000000u / k;
  sec = c.sec + static_cast<std::int64_t>(ms / 1000u);
  std::int64_t ns = static_cast<std::int64_t>(c.nanosec) +
    static_cast<std::int64_t>((ms % 1000u) * 1000000u + (e % k) * p);
  sec += ns / 1000000000;
  ns %= 1000000000;
  ns += static_cast<std::int64_t>(ms) * c.drift_ppm;
  while (ns < 0) {
    ns += 1000000000;
    --sec;
  }
  while (ns >= 1000000000) {
    ns -= 1000000000;
    ++sec;
  }
  nsec = ns;
  return true;
}

TEST(TimeSyncConfig, RejectsATickHzOutsideCtl8)
{
    EXPECT_THROW(TimeSync(0u), std::invalid_argument);
    EXPECT_THROW(TimeSync(999u), std::invalid_argument);
    EXPECT_THROW(TimeSync(1500u), std::invalid_argument);
    EXPECT_THROW(TimeSync(3000u), std::invalid_argument) << "k=3 does not divide 10^6";
    EXPECT_NO_THROW(TimeSync(1000u));
    EXPECT_NO_THROW((void)TimeSync(kTickHz));
}

TEST(TimeSyncEstimate, HasNoEstimateBeforeTheFirstSample)
{
    TimeSync sync(kTickHz);
    EXPECT_FALSE(sync.has_estimate());
    TimeCorrection out;
    EXPECT_FALSE(sync.correction(out));
    EXPECT_FALSE(sync.moved_since(out));
}

TEST(TimeSyncEstimate, ReportsZerosWithoutAnEstimate)
{
    TimeSync sync(kTickHz);
    EXPECT_EQ(sync.offset_ns(), 0);
    EXPECT_EQ(sync.drift_ppm(), 0);
    EXPECT_EQ(sync.round_trip_ns(), 0u);
}

TEST(TimeSyncEstimate, ReportsTheLatestRoundTrip)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.rtt_ns = 3000000;
    mcu.sample(sync, 0);
    EXPECT_EQ(sync.round_trip_ns(), 3000000);
    mcu.rtt_ns = 4000000;
    mcu.sample(sync, 50000000);
    EXPECT_EQ(sync.round_trip_ns(), 4000000) << "the newest trip wins, not the first";
}

TEST(TimeSyncEstimate, NormalizesANegativeNanosecondField)
{
    TimeSync sync(kTickHz);
    sync.add_sample(0, 2000000, -5000000000, 0);
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_EQ(out.sec, -6);
    EXPECT_EQ(out.nanosec, 999000000u);
    EXPECT_EQ(ros_ns_of(out), -5001000000);
}

TEST(TimeSyncEstimate, CorrectsExactlyOnASymmetricLinkWithoutDrift)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
  // Symmetric delay puts the arrival midpoint exactly on the PONG tick,
  // which the MCU stamps halfway through the round trip.
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    const std::uint32_t tick0 = mcu.tick_at(7 * 50000000 + mcu.rtt_ns / 2);
    EXPECT_EQ(out.tick0, tick0);
    EXPECT_EQ(ros_ns_of(out), mcu.true_ros(tick0));
    EXPECT_EQ(sync.offset_ns(), 0);
    EXPECT_EQ(sync.drift_ppm(), 0);
    EXPECT_EQ(sync.round_trip_ns(), mcu.rtt_ns);
}

// The bridge reads the PONG on a poll timer, so its arrival is noticed some
// time after the wire delivered it. That latency is one-sided: it can only
// make an estimate late, never early. Some trips are noticed promptly and
// most are not, so the fastest trip is the one that measures the wire, and
// the estimate must read the MCU clock through it rather than averaging the
// poll delay into the offset.
TEST(TimeSyncEstimate, AOneSidedArrivalDelayDoesNotBiasTheOffset)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
  // Seven trips are noticed 3 ms late; the second is noticed at once.
    const std::int64_t late_ns = 3000000;
    for (int i = 0; i < 8; ++i) {
    const std::int64_t send = static_cast<std::int64_t>(i) * 50000000;
    const std::int64_t dispatch = i == 1 ? 0 : late_ns;
    const std::int64_t recv = send + mcu.rtt_ns + dispatch;
    sync.add_sample(send, recv, mcu.ros_at(recv), mcu.tick_at(send + mcu.rtt_ns / 2));
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    const std::uint32_t tick0 = mcu.tick_at(7 * 50000000 + mcu.rtt_ns / 2);
    EXPECT_EQ(out.tick0, tick0);
    EXPECT_EQ(ros_ns_of(out), mcu.true_ros(tick0))
        << "the arrival dispatch delay moved the offset by "
        << ros_ns_of(out) - mcu.true_ros(tick0) << " ns";
}

TEST(TimeSyncEstimate, FollowsAFixedRosSkew)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.skew_ns = 2000000000;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_EQ(ros_ns_of(out), mcu.true_ros(out.tick0));
    EXPECT_EQ(sync.offset_ns(), mcu.skew_ns);
}

TEST(TimeSyncEstimate, Tracks5000ppmOfDriftInsideTheScenarioBound)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.drift = 5000.0 / 1000000.0;
    mcu.skew_ns = 500000000;
  // Sixteen PINGs five seconds apart: the full SES-24 window of drift.
    for (int i = 0; i < 16; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 5000000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
  // The fit measures ROS nanoseconds per nominal MCU millisecond, so a
  // clock 1.005 times too fast reads (1 / 1.005 - 1) of that, not -5000.
  // Tick quantization is half a microsecond per sample, far below one ppm
  // over the 75 s the fit spans.
    const int want = static_cast<int>(std::llround((1.0 / (1.0 + mcu.drift) - 1.0) * 1000000.0));
    EXPECT_NEAR(sync.drift_ppm(), want, 2);
  // The phase offset stays at the skew instead of absorbing the drift: the
  // drift term carries the anchor on its own.
    EXPECT_NEAR(sync.offset_ns(), mcu.skew_ns, 100000);
  // The MCU reads within the scenario bound five seconds past the anchor.
    const std::uint32_t later = out.tick0 + 5000000u;
    std::int64_t sec = 0;
    std::int64_t nsec = 0;
    ASSERT_TRUE(mcu_time(out, later, sec, nsec));
    EXPECT_NEAR(sec * 1000000000 + nsec, mcu.true_ros(later), kScenarioBoundNs);
}

TEST(TimeSyncEstimate, TracksTheRosRateNotTheSteadyRate)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
  // ROS runs 1% fast while the MCU is exact: the drift the correction
  // carries is the ROS rate, +10000 ppm ([TIM-4]).
    mcu.ros_drift = 0.01;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_NEAR(sync.drift_ppm(), 10000, 2);
    EXPECT_EQ(out.tick0, mcu.tick_at(7 * 50000000 + mcu.rtt_ns / 2));
  // The midpoint halves the steady round trip, so a ROS rate off the
  // steady rate biases the anchor by half the round trip's own rate
  // difference: 2 ms at 1% is 10 us. The slope, from differences, stays
  // exact.
    const std::int64_t err = ros_ns_of(out) - mcu.true_ros(out.tick0);
    EXPECT_NEAR(err > 0 ? err : -err, mcu.rtt_ns * mcu.ros_drift / 2, 1000);
}

TEST(TimeSyncEstimate, ForgetsSamplesPastTheWindow)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    for (int i = 0; i < 16; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 5000000000);
    }
    TimeCorrection still;
    ASSERT_TRUE(sync.correction(still));
    EXPECT_EQ(still.drift_ppm, 0);
    SimMcu fast = mcu;
    fast.drift = 8000.0 / 1000000.0;
    for (int i = 16; i < 32; ++i) {
    fast.sample(sync, static_cast<std::int64_t>(i) * 5000000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    const int want = static_cast<int>(std::llround((1.0 / (1.0 + fast.drift) - 1.0) * 1000000.0));
    EXPECT_NEAR(sync.drift_ppm(), want, 2) << "only the 16 most recent samples fit";
    EXPECT_NEAR(sync.offset_ns(), fast.skew_ns, 100000) << "forgetting keeps the phase";
    EXPECT_NEAR(ros_ns_of(out), fast.true_ros(out.tick0), kScenarioBoundNs)
        << "the anchor turns over with the window";
}

TEST(TimeSyncEstimate, TheLowestRoundTripSamplesSetTheOffset)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
  // Even samples fly symmetric in 1 ms; odd samples queue 5 ms extra on the
  // way back, biasing their midpoint by half of that.
    for (int i = 0; i < 16; ++i) {
    const std::int64_t at = static_cast<std::int64_t>(i) * 5000000000;
    if (i % 2 == 0) {
      mcu.sample(sync, at);
    } else {
      sync.add_sample(at, at + mcu.rtt_ns + 5000000, mcu.ros_at(at + mcu.rtt_ns + 5000000),
                            mcu.tick_at(at));
    }
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
  // Averaging all sixteen would sit 1.25 ms high; the quartile stays near.
    EXPECT_NEAR(ros_ns_of(out), mcu.true_ros(out.tick0), 500000);
}

TEST(TimeSyncEstimate, SurvivesATickWraparound)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
  // One millisecond per sample at 1 MHz, starting a thousand ticks below
  // the wrap.
    const std::uint32_t start = 0xFFFFFFFFu - 999u;
    for (int i = 0; i < 8; ++i) {
    const std::uint32_t tick = start + static_cast<std::uint32_t>(i) * 1000u;
    const std::int64_t at = static_cast<std::int64_t>(i) * 1000000;
    sync.add_sample(at, at + mcu.rtt_ns, mcu.ros_at(at + mcu.rtt_ns), tick);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_EQ(out.drift_ppm, 0);
    EXPECT_EQ(ros_ns_of(out), 7 * 1000000 + mcu.rtt_ns / 2);
}

TEST(TimeSyncEstimate, ClampsTheDriftTo20000ppm)
{
  // A fast clock packs more ticks into each real millisecond, so the ROS
  // nanoseconds to add per nominal millisecond come out negative.
    TimeSync fast(kTickHz);
    SimMcu mcu;
    mcu.drift = 50000.0 / 1000000.0;
    for (int i = 0; i < 16; ++i) {
    mcu.sample(fast, static_cast<std::int64_t>(i) * 5000000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(fast.correction(out));
    EXPECT_EQ(out.drift_ppm, -20000);
    TimeSync slow(kTickHz);
    mcu.drift = -50000.0 / 1000000.0;
    for (int i = 0; i < 16; ++i) {
    mcu.sample(slow, static_cast<std::int64_t>(i) * 5000000000);
    }
    ASSERT_TRUE(slow.correction(out));
    EXPECT_EQ(out.drift_ppm, 20000);
}

TEST(TimeSyncEstimate, ReportsMovedPast100us)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection sent;
    ASSERT_TRUE(sync.correction(sent));
    EXPECT_FALSE(sync.moved_since(sent));
  // The MCU clock jumps 300 us: four fresh samples carry the new offset
  // into the lowest round trip quartile, past the bar.
    SimMcu jumped = mcu;
    jumped.skew_ns += 3 * kMoveNs;
    for (int i = 8; i < 12; ++i) {
    jumped.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    EXPECT_TRUE(sync.moved_since(sent));
  // An 80 us jump stays under the bar.
    TimeSync small(kTickHz);
    for (int i = 0; i < 8; ++i) {
    mcu.sample(small, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection base;
    ASSERT_TRUE(small.correction(base));
    SimMcu drifted = mcu;
    drifted.skew_ns += 80000;
    for (int i = 8; i < 12; ++i) {
    drifted.sample(small, static_cast<std::int64_t>(i) * 50000000);
    }
    EXPECT_FALSE(small.moved_since(base));
}

TEST(TimeSyncEstimate, StaysPutAcrossOneMoreDriftedSample)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.drift = 5000.0 / 1000000.0;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    mcu.sample(sync, 8 * 50000000);
    EXPECT_FALSE(sync.moved_since(out)) << "one more sample is not a move";
}

TEST(TimeSyncEstimate, ResetClearsTheEstimate)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.sample(sync, 0);
    ASSERT_TRUE(sync.has_estimate());
    sync.reset();
    EXPECT_FALSE(sync.has_estimate());
    TimeCorrection out;
    EXPECT_FALSE(sync.correction(out));
}

// One sample past the window still anchors the newest tick: the ring advanced
// an odd number of times, so a reversed step would scramble which sample each
// window slot reads.
TEST(TimeSyncEstimate, RotatingPastTheWindowKeepsTheNewestSamples)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    for (int i = 0; i < 17; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    const std::uint32_t tick0 = mcu.tick_at(16 * 50000000 + mcu.rtt_ns / 2);
    EXPECT_EQ(out.tick0, tick0);
    EXPECT_EQ(ros_ns_of(out), mcu.true_ros(tick0));
    EXPECT_EQ(sync.offset_ns(), 0);
    EXPECT_EQ(sync.drift_ppm(), 0);
    EXPECT_EQ(sync.round_trip_ns(), mcu.rtt_ns);
}

// With equal round trips the older sample must not displace the newer one
// from the quartile: the jump leaves a spurious slope that lifts the anchor
// a third of the jump above the new line, while displacing would sag it by a
// quarter of the jump the other way.
TEST(TimeSyncEstimate, QuartileTieEvictionKeepsTheNewest)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.sample(sync, 0);
    SimMcu jumped = mcu;
    jumped.skew_ns += 400000;
    for (int i = 1; i < 5; ++i) {
    jumped.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_GT(ros_ns_of(out) - jumped.true_ros(out.tick0), 80000);
}

// With duplicate lowest round trips the eviction drops the oldest holder:
// the jump sits between the two oldest samples, so keeping the oldest one
// instead would trade a jumped sample for an old one and drop the anchor.
TEST(TimeSyncEstimate, QuartileEvictsTheOldestMaximum)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.rtt_ns = 1000000;
    mcu.sample(sync, 0);
    SimMcu jumped = mcu;
    jumped.skew_ns += 400000;
    mcu.rtt_ns = 5000000;
    mcu.sample(sync, 50000000);
    for (int i = 2; i < 5; ++i) {
    jumped.rtt_ns = 5000000;
    jumped.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_GT(ros_ns_of(out) - jumped.true_ros(out.tick0), -2250000);
}

// A lone outlying sample must not drag the anchor: the quartile holds the
// newest exact samples, so the anchor stays near their line, while reading
// the window by quotient instead of remainder would anchor on the outlier.
// The quartile prefers the lower round trip even across a jump: the old
// 5 ms sample displaces the jumped 9 ms one, so the anchor sags toward the
// old line instead of sitting on the new one.
TEST(TimeSyncEstimate, QuartilePrefersTheLowerRoundTrip)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.rtt_ns = 5000000;
    mcu.sample(sync, 0);
    SimMcu jumped = mcu;
    jumped.skew_ns += 400000;
    jumped.rtt_ns = 9000000;
    jumped.sample(sync, 50000000);
    for (int i = 2; i < 5; ++i) {
    jumped.rtt_ns = 1000000;
    jumped.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_GT(ros_ns_of(out) - jumped.true_ros(out.tick0), 600000);
}

TEST(TimeSyncEstimate, QuartileIgnoresAnOutlyingSample)
{
    TimeSync sync(kTickHz);
    SimMcu outlier = SimMcu();
    outlier.skew_ns += 5000000;
    outlier.sample(sync, 0);
    SimMcu mcu;
    for (int i = 1; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_NEAR(ros_ns_of(out), mcu.true_ros(out.tick0), 1500000);
}

// A zero round trip at the origin anchors exactly at zero: the correction
// splits zero seconds into zero seconds and zero nanoseconds, not a borrowed
// second with a full billion nanoseconds.
TEST(TimeSyncEstimate, ZeroSampleAnchorsAtZero)
{
    TimeSync sync(kTickHz);
    sync.add_sample(0, 0, 0, 0);
    ASSERT_TRUE(sync.has_estimate());
    TimeCorrection out;
    ASSERT_TRUE(sync.correction(out));
    EXPECT_EQ(out.tick0, 0u);
    EXPECT_EQ(out.sec, 0);
    EXPECT_EQ(out.nanosec, 0u);
    EXPECT_EQ(ros_ns_of(out), 0);
}

// On a drifted line the prediction tracks the drift, so one more on-line
// sample is not a move: flipping the drift sign in the prediction would read
// it as a jump past the bar.
TEST(TimeSyncEstimate, MovedStaysFalseOnADriftedLine)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.ros_drift = 0.01;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection sent;
    ASSERT_TRUE(sync.correction(sent));
    mcu.sample(sync, static_cast<std::int64_t>(8) * 50000000);
    EXPECT_FALSE(sync.moved_since(sent));
}

// The bar is strict: once the window holds only jumped samples, a jump of
// exactly the threshold reads exactly at the bar and is not a move.
TEST(TimeSyncEstimate, MovedIgnoresExactly100us)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection sent;
    ASSERT_TRUE(sync.correction(sent));
    SimMcu jumped = mcu;
    jumped.skew_ns += kMoveNs;
    for (int i = 8; i < 24; ++i) {
    jumped.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    EXPECT_FALSE(sync.moved_since(sent));
}

// Taking one sample too many into the quartile pulls the anchor toward the
// old line, so a 90 us jump reads past the bar with four samples and would
// read below it with five.
TEST(TimeSyncEstimate, MovedReports90000)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    for (int i = 0; i < 8; ++i) {
    mcu.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    TimeCorrection sent;
    ASSERT_TRUE(sync.correction(sent));
    SimMcu jumped = mcu;
    jumped.skew_ns += 90000;
    for (int i = 8; i < 12; ++i) {
    jumped.sample(sync, static_cast<std::int64_t>(i) * 50000000);
    }
    EXPECT_TRUE(sync.moved_since(sent));
}

TEST(TimeSyncEstimate, ReportsTheLatestRoundTripAfterTwoSamples)
{
    TimeSync sync(kTickHz);
    SimMcu mcu;
    mcu.rtt_ns = 3000000;
    mcu.sample(sync, 0);
    mcu.rtt_ns = 7000000;
    mcu.sample(sync, 50000000);
    EXPECT_EQ(sync.round_trip_ns(), 7000000);
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

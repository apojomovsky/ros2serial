// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The bridge publishes /diagnostics from its poll timer: a Bridge on a pty
// reports boot_wait before any HELLO and records one during the wait, with
// the session values as key/value pairs.
#include <gtest/gtest.h>

#include <fcntl.h>
#include <malloc.h>
#include <pty.h>
#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "frame_helpers.hpp"
#include "r2s_bridge/bridge.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

// A pty pair the bridge opens as its port: the test writes MCU bytes to the
// master side. Throws when the pair cannot be made.
class Pty
{
public:
  Pty()
  {
    if (openpty(&master_, &slave_, nullptr, nullptr, nullptr) != 0) {
      throw std::runtime_error(std::string("openpty failed: ") + std::strerror(errno));
    }
    char name[64];
    if (ptsname_r(master_, name, sizeof name) != 0) {
      throw std::runtime_error(std::string("ptsname_r failed: ") + std::strerror(errno));
    }
    path_ = name;
    ::close(slave_);
    slave_ = -1;
  }
  ~Pty()
  {
    if (master_ >= 0) {
      ::close(master_);
    }
  }
  Pty(const Pty &) = delete;
  Pty & operator=(const Pty &) = delete;

  const std::string & path() const
  {
    return path_;
  }
  int master() const
  {
    return master_;
  }

  // Hangs the slave side up, the way an unplugged link reads.
  void close_master()
  {
    if (master_ >= 0) {
      ::close(master_);
      master_ = -1;
    }
  }

  void write_all(const std::vector<std::uint8_t> & bytes)
  {
    std::size_t offset = 0;
    while (offset < bytes.size()) {
      const ssize_t done = ::write(master_, bytes.data() + offset, bytes.size() - offset);
      if (done <= 0) {
        throw std::runtime_error(std::string("pty write failed: ") + std::strerror(errno));
      }
      offset += static_cast<std::size_t>(done);
    }
  }

private:
  int master_ = -1;
  int slave_ = -1;
  std::string path_;
};

// The allocator's in-use heap bytes. A replaced timer the executor keeps
// stays allocated, so re-arms that reuse the timer read flat here.
std::size_t heap_in_use_bytes()
{
  return mallinfo2().uordblks;
}

std::map<std::string, std::string> values_of(const diagnostic_msgs::msg::DiagnosticArray & message)
{
  std::map<std::string, std::string> out;
  for (const diagnostic_msgs::msg::KeyValue & value : message.status[0].values) {
    out[value.key] = value.value;
  }
  return out;
}

class BridgeDiagnostics : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(BridgeDiagnostics, PublishesBootWaitThenHandshaking)
{
    Pty pty;
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {rclcpp::Parameter("port", pty.path()), rclcpp::Parameter("boot_wait_ms", 5000)});
    auto bridge = std::make_shared<r2s_bridge::Bridge>(options);
    auto probe = std::make_shared<rclcpp::Node>("diag_probe");
    std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
    auto sub = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
    [&received](diagnostic_msgs::msg::DiagnosticArray msg) {received.push_back(std::move(msg));});
    const auto both = [&bridge, &probe]() {
      rclcpp::spin_some(bridge);
      rclcpp::spin_some(probe);
    };
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (received.empty() && std::chrono::steady_clock::now() < deadline) {
    both();
    }
    ASSERT_FALSE(received.empty()) << "the bridge publishes /diagnostics on its poll timer";
  // boot_wait_ms outlasts any loaded poll loop, so the first message still
  // reports the wait even when polling slows down.
    EXPECT_EQ(received.back().status[0].message, "boot_wait");
    EXPECT_EQ(values_of(received.back()).at("session token"), "0");
    EXPECT_NE(received.back().header.stamp, builtin_interfaces::msg::Time())
        << "the bridge stamps what the builder leaves zero";

    std::vector<std::uint8_t> decoded{kHelperControl, 0u};
    const std::vector<std::uint8_t> hello = helper_hello(7u, 2u);
    decoded.insert(decoded.end(), hello.begin(), hello.end());
    pty.write_all(helper_wire_of(helper_with_check(decoded)));
    const auto shaking = [&received]() {
      return !received.empty() && received.back().status[0].message == "handshaking";
    };
    const auto moved = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!shaking() && std::chrono::steady_clock::now() < moved) {
    both();
    }
    ASSERT_TRUE(shaking()) << "a HELLO moves the published link state";
    const std::map<std::string, std::string> values = values_of(received.back());
    EXPECT_EQ(values.at("session token"),
          "7") << "the MCU echo is reported until READY assigns one";
    EXPECT_EQ(values.at("resets"), "0");
    EXPECT_EQ(received.back().status[0].hardware_id, pty.path());
}

// Polls publish the entry into and the exit from CONNECTED, in addition
// to the period: a HELLO with no topics is recorded during the wait and
// connects the link at its expiry, and hanging the port up disconnects it
// on the next poll.
TEST_F(BridgeDiagnostics, PublishesEnteringAndLeavingConnected)
{
    Pty pty;
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {rclcpp::Parameter("port", pty.path()), rclcpp::Parameter("boot_wait_ms", 5000)});
    auto bridge = std::make_shared<r2s_bridge::Bridge>(options);
    auto probe = std::make_shared<rclcpp::Node>("diag_transition_probe");
    std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
    auto sub = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
    [&received](diagnostic_msgs::msg::DiagnosticArray msg) {received.push_back(std::move(msg));});
    const auto pump_probe_until = [&probe, &received](std::size_t count) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (received.size() < count && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(probe);
      }
    };
    // The first poll opens the port and publishes the wait, so the polls
    // below start from a published baseline instead of the due period.
    bridge->poll();
    pump_probe_until(1u);
    ASSERT_FALSE(received.empty()) << "the bridge publishes /diagnostics on its first poll";
    EXPECT_EQ(received.back().status[0].message, "boot_wait");

    std::vector<std::uint8_t> decoded{kHelperControl, 0u};
    const std::vector<std::uint8_t> hello = helper_hello(0u, 0u);
    decoded.insert(decoded.end(), hello.begin(), hello.end());
    pty.write_all(helper_wire_of(helper_with_check(decoded)));
    // The recorded HELLO starts the walk at the wait's expiry, so polls
    // across it publish the entry into connected instead of one poll.
    // The loop polls the bridge itself: parking in the probe's pump
    // would stall the wait it waits for.
    const auto entered_by = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    const std::size_t before = received.size();
    while ((received.size() == before ||
      received.back().status[0].message != "connected") &&
      std::chrono::steady_clock::now() < entered_by) {
      bridge->poll();
      rclcpp::spin_some(probe);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_GT(received.size(), before) << "polls across the wait publish the entry into connected";
    EXPECT_EQ(received.back().status[0].message, "connected");
    const std::map<std::string, std::string> entered = values_of(received.back());
    EXPECT_NE(entered.at("connected at"), "not available");
    EXPECT_GT(std::stoll(entered.at("connected at")), 0);
    EXPECT_EQ(entered.at("boot wait expired"), "false")
        << "the HELLO arrived during the boot wait";

    pty.close_master();
    const std::size_t parted = received.size();
    bridge->poll();
    pump_probe_until(parted + 1u);
    ASSERT_GT(received.size(), parted) << "one poll publishes the exit from connected";
    EXPECT_EQ(received.back().status[0].message, "disconnected");
    EXPECT_EQ(values_of(received.back()).at("connected at"), "not available");
}

// The receive path is woken by the port, not by the timer: a HELLO written
// to the pty must reach the session through the waitable alone, with no poll
// pass of any kind, or every arrival waits for the period.
TEST_F(BridgeDiagnostics, AReadablePortDrivesTheSessionWithNoPoll)
{
    Pty pty;
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {rclcpp::Parameter("port", pty.path()), rclcpp::Parameter("boot_wait_ms", 60000)});
    auto bridge = std::make_shared<r2s_bridge::Bridge>(options);
    auto probe = std::make_shared<rclcpp::Node>("wake_probe");
    std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
    auto sub = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
    [&received](diagnostic_msgs::msg::DiagnosticArray msg) {received.push_back(std::move(msg));});
    const auto both = [&bridge, &probe]() {
      rclcpp::spin_some(bridge);
      rclcpp::spin_some(probe);
    };
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (received.empty() && std::chrono::steady_clock::now() < deadline) {
    both();
    }
    ASSERT_FALSE(received.empty());
  // The node's waitable watches the descriptor the session opened, so the
  // wakeup below travels the receive path and not the timer.
    EXPECT_GE(bridge->link_waitable()->watched(), 0)
        << "the bridge must wait on the port it opened";

    std::vector<std::uint8_t> decoded{kHelperControl, 0u};
    const std::vector<std::uint8_t> hello = helper_hello(9u, 1u);
    decoded.insert(decoded.end(), hello.begin(), hello.end());
    pty.write_all(helper_wire_of(helper_with_check(decoded)));

  // The wait set holds the timer as well as the waitable, so this loop
  // proves delivery through the wired node, not waitable-only delivery:
  // the isolation lives in test_link_waitable.cpp, which drives the wait
  // set by hand with no timer.
  // The recorded HELLO keeps the published state on boot_wait: its token
  // reaching the diagnostics proves the byte arrived with no poll.
    const auto recorded = [&received]() {
      return !received.empty() && values_of(received.back()).at("session token") == "9";
    };
    const auto moved = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!recorded() && std::chrono::steady_clock::now() < moved) {
    both();
    }
    EXPECT_TRUE(recorded()) << "a byte must reach the session through the waitable";
}

// A Bridge whose /diagnostics publish throws on demand, standing in for the
// teardown race that takes the typed publish down on a later rclcpp.
class ThrowingBridge : public r2s_bridge::Bridge
{
public:
  explicit ThrowingBridge(const rclcpp::NodeOptions & options)
  : Bridge(options)
  {
  }
  bool fail_publish = false;

protected:
  void publish_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & message) override
  {
    if (fail_publish) {
      throw std::runtime_error("injected diagnostics failure");
    }
    Bridge::publish_diagnostics(message);
  }
};

// The one-shot timer never sleeps longer than its one-second ceiling, and
// never before the earliest real deadline.
TEST(OneShotTimer, ClampDelayRespectsDeadlineAndCeiling)
{
    const auto now = std::chrono::seconds(1000);
    EXPECT_EQ(
      Bridge::clamp_delay(now, now + std::chrono::milliseconds(250)),
      std::chrono::milliseconds(250));
    EXPECT_EQ(
      Bridge::clamp_delay(now, now + std::chrono::seconds(10)), std::chrono::seconds(1))
        << "the safety ceiling caps an idle link at one second";
    EXPECT_EQ(Bridge::clamp_delay(now, now - std::chrono::seconds(1)), std::chrono::microseconds(1))
        << "an overdue deadline fires at once, with a positive period";
}

TEST_F(BridgeDiagnostics, NextDeadlineIsTheEarliestWork)
{
    Pty pty;
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {rclcpp::Parameter("port", pty.path()), rclcpp::Parameter("boot_wait_ms", 60000)});
    auto bridge = std::make_shared<r2s_bridge::Bridge>(options);
    // The router runs on the steady clock, so the test reads the same one.
    const auto clock_now = []() {
      return std::chrono::steady_clock::now().time_since_epoch();
    };
    const auto deadline = bridge->next_deadline();
    ASSERT_TRUE(deadline.has_value());
    // Diagnostics are due at once, the boot wait in a minute.
    EXPECT_LE(*deadline, clock_now());
    bridge->poll();
    const auto rearmed = bridge->next_deadline();
    ASSERT_TRUE(rearmed.has_value());
    EXPECT_GT(*rearmed, clock_now()) << "the poll served the due diagnostics";
    EXPECT_LE(*rearmed, clock_now() + std::chrono::seconds(1))
        << "the next wakeup is the diagnostics period, not the boot wait";
}

// Every receive re-arms the one-shot timer, tens of times per second on a
// live link, so each re-arm must reuse the timer instead of replacing it:
// fifty thousand re-arms collected by a spinning executor hold no more
// heap than a short idle window does.
TEST_F(BridgeDiagnostics, RepeatedArmsWithExecutorDoNotGrowTheHeap)
{
    Pty pty;
    rclcpp::NodeOptions options;
    options.parameter_overrides(
    {rclcpp::Parameter("port", pty.path()), rclcpp::Parameter("boot_wait_ms", 60000)});
    auto bridge = std::make_shared<r2s_bridge::Bridge>(options);
    rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 1u);
    executor.add_node(bridge);
    for (int i = 0; i < 1000; ++i) {
    bridge->link_waitable()->trigger();
    executor.spin_some(std::chrono::milliseconds(0));
    }
    const std::size_t base = heap_in_use_bytes();
    for (int i = 0; i < 50000; ++i) {
    bridge->link_waitable()->trigger();
    executor.spin_some(std::chrono::milliseconds(0));
    }
    const std::size_t after = heap_in_use_bytes();
    const std::size_t growth = after > base ? after - base : 0u;
    EXPECT_LE(growth, 1u << 20)
      << "re-arming the timer keeps every replaced timer: heap grew " << growth << " bytes";
}

// A flooded link must not hold the executor inside one receive pass: the
// heartbeat and /diagnostics keep their period while a writer saturates the
// port with heartbeat frames. Each pass does bounded work and re-arms, so
// the timer interleaves with the flood instead of waiting behind it.
TEST_F(BridgeDiagnostics, FloodKeepsHeartbeatAndDiagnosticsOnPeriod)
{
    Pty pty;
    ASSERT_EQ(::fcntl(pty.master(), F_SETFL, O_NONBLOCK), 0) << "the flood writes never block";
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("port", pty.path())});
    auto bridge = std::make_shared<r2s_bridge::Bridge>(options);
    auto probe = std::make_shared<rclcpp::Node>("diag_flood_probe");
    std::mutex mutex;
    struct Record
    {
      std::chrono::steady_clock::time_point at;
      std::string state;
    };
    std::vector<Record> received;
    auto sub = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
    [&](diagnostic_msgs::msg::DiagnosticArray msg) {
      const std::lock_guard<std::mutex> guard(mutex);
      received.push_back(
        {std::chrono::steady_clock::now(), msg.status.empty() ? "" : msg.status[0].message});
    });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(bridge);
    executor.add_node(probe);
    std::thread spinner([&executor]() {executor.spin();});
    const auto has_state = [&](const std::string & want) {
      const std::lock_guard<std::mutex> guard(mutex);
      for (const Record & record : received) {
      if (record.state == want) {
        return true;
      }
      }
      return false;
    };
    const auto wait_for = [&](const std::string & want) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (!has_state(want) && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return has_state(want);
    };
    ASSERT_TRUE(wait_for("boot_wait")) << "the bridge opens the pty";
    std::vector<std::uint8_t> decoded{kHelperControl, 0u};
    const std::vector<std::uint8_t> hello = helper_hello(0u, 0u);
    decoded.insert(decoded.end(), hello.begin(), hello.end());
    pty.write_all(helper_wire_of(helper_with_check(decoded)));
    ASSERT_TRUE(wait_for("connected")) << "a HELLO with no topics connects the link";
    std::uint8_t seq = 0;
    const auto heartbeat_wire = [&seq]() {
      std::vector<std::uint8_t> heartbeat{0x04u, seq++};
      heartbeat.insert(heartbeat.end(), 8u, 0x00u);
      return helper_wire_of(helper_with_check(heartbeat));
    };
    std::vector<std::uint8_t> bridge_bytes;
    const auto flood_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
    const auto flood_start = std::chrono::steady_clock::now();
    std::uint8_t chunk[4096]{};
    while (std::chrono::steady_clock::now() < flood_until) {
    const std::vector<std::uint8_t> unit = heartbeat_wire();
    (void)::write(pty.master(), unit.data(), unit.size());
    const ssize_t done = ::read(pty.master(), chunk, sizeof chunk);
    if (done > 0) {
      bridge_bytes.insert(bridge_bytes.end(), chunk, chunk + done);
    }
    }
    executor.cancel();
    spinner.join();
    std::vector<Record> window;
    {
    const std::lock_guard<std::mutex> guard(mutex);
    for (const Record & record : received) {
      if (record.at >= flood_start) {
      window.push_back(record);
      }
    }
    }
    ASSERT_GE(window.size(), 2u) << "the flood carries at least two diagnostics periods";
    for (std::size_t i = 0; i < window.size(); ++i) {
    EXPECT_EQ(window[i].state, "connected") << "the flood keeps the link up";
    if (i > 0) {
      EXPECT_LT(
        window[i].at - window[i - 1].at, std::chrono::milliseconds(2000))
        << "/diagnostics keeps its period under flood";
    }
    }
    std::size_t heartbeats = 0;
    std::vector<std::uint8_t> unit;
    for (const std::uint8_t byte : bridge_bytes) {
    unit.push_back(byte);
    if (byte != 0x00u) {
      continue;
    }
    const std::vector<std::uint8_t> frame = helper_decode_unit(unit);
    unit.clear();
    if (frame.size() == 4u && frame[0] == 0x04u) {
      ++heartbeats;
    }
    }
    EXPECT_GE(heartbeats, 2u) << "the host heartbeat keeps its period under flood";
}

TEST_F(BridgeDiagnostics, ThrowingDiagnosticsPublishIsSurvived)
{
    Pty pty;
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("port", pty.path())});
    auto bridge = std::make_shared<ThrowingBridge>(options);
    auto probe = std::make_shared<rclcpp::Node>("diag_fail_probe");
    std::vector<diagnostic_msgs::msg::DiagnosticArray> received;
    auto sub = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
    [&received](diagnostic_msgs::msg::DiagnosticArray msg) {received.push_back(std::move(msg));});
    bridge->poll();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (received.empty() && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(probe);
    }
    ASSERT_FALSE(received.empty()) << "the bridge publishes /diagnostics while healthy";
  // The injected failure stands in for the teardown race: the poll entry
  // must swallow it instead of aborting.
    bridge->fail_publish = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    EXPECT_NO_THROW(bridge->poll()) << "a failed /diagnostics publish never aborts the bridge";
  // The bridge keeps polling: the next period publishes again.
    bridge->fail_publish = false;
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    const std::size_t before = received.size();
    bridge->poll();
    const auto again = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (received.size() == before && std::chrono::steady_clock::now() < again) {
    rclcpp::spin_some(probe);
    }
    EXPECT_GT(received.size(), before) << "the bridge keeps reporting after the failure";
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

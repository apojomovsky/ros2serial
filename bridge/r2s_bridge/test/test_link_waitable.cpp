// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The link waitable: a pty stands in for the port, and each test drives one
// wait set by hand instead of an executor, so what it asserts is the wakeup
// itself rather than a callback that a poll loop could have produced.
#include <gtest/gtest.h>

#include <pty.h>
#include <rcl/rcl.h>
#include <rclcpp/version.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <thread>
#include <stdexcept>
#include <string>

#include <rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>

#include "r2s_bridge/link_waitable.hpp"
#include "r2s_bridge/session.hpp"
#include "r2s_bridge/termios_transport.hpp"
#include "manual_clock.hpp"
#include "slot_guard.hpp"

namespace r2s_bridge
{
namespace test
{
namespace
{

// A pty pair the test writes to like the MCU side: the transport owns the
// slave and the test holds the master.
class Pty
{
public:
  Pty()
  {
    if (openpty(&master_, &slave_, nullptr, nullptr, nullptr) != 0) {
      throw std::runtime_error(std::string("openpty failed: ") + std::strerror(errno));
    }
    char name[256]{};
    if (ptsname_r(master_, name, sizeof name) != 0) {
      throw std::runtime_error(std::string("ptsname_r failed: ") + std::strerror(errno));
    }
    name_ = name;
  }
  ~Pty()
  {
    if (master_ >= 0) {
      ::close(master_);
    }
    if (slave_ >= 0) {
      ::close(slave_);
    }
  }
  Pty(const Pty &) = delete;
  Pty & operator=(const Pty &) = delete;

  const std::string & name() const {return name_;}
  int master() const {return master_;}
  int slave() const {return slave_;}
  void close_master()
  {
    if (master_ >= 0) {
      ::close(master_);
      master_ = -1;
    }
  }
  void close_slave()
  {
    if (slave_ >= 0) {
      ::close(slave_);
      slave_ = -1;
    }
  }
  void write_byte()
  {
    const std::uint8_t byte = 0x5a;
    if (::write(master_, &byte, 1) != 1) {
      throw std::runtime_error(std::string("pty write failed: ") + std::strerror(errno));
    }
  }

private:
  int master_ = -1;
  int slave_ = -1;
  std::string name_;
};

class LinkWaitableTest : public ::testing::Test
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

  // The table is process-global: the guard fails the test that leaks a
  // slot instead of a later one.
  SlotLeakGuard leak_guard_;
};

// One bounded wait on a wait set holding the waitable's guard condition. The
// wait set is cleared and refilled every time, as the executor's rebuild does,
// so the arrays never carry a stale entry between waits.
rcl_ret_t wait_once(
  rcl_wait_set_t & wait_set, LinkWaitable & waitable,
  std::chrono::nanoseconds how)
{
  rcl_ret_t status = rcl_wait_set_clear(&wait_set);
  if (status != RCL_RET_OK) {
    return status;
  }
  waitable.add_to_wait_set(wait_set);
  return rcl_wait(&wait_set, how.count());
}

// The guard condition fires before the ready callback counts the wakeup, so a
// wait that returned still has to wait for the count.
void await_wakeup(const std::atomic<int> & wakeups)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (wakeups.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

// One hangup wakeup parks the helper: the pending latch holds the next poll
// until the executor runs, so the poll count stops growing instead of
// spinning on the dead link.
void expect_one_wakeup_then_park(
  LinkWaitable & waitable, rcl_wait_set_t & wait_set, std::atomic<int> & wakeups)
{
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  EXPECT_TRUE(waitable.is_ready(wait_set));
  await_wakeup(wakeups);
  EXPECT_EQ(wakeups.load(), 1) << "a hangup wakes the receive path exactly once";
  waitable.execute(waitable.take_data());
  const std::uint64_t polls = waitable.poll_count();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_LE(waitable.poll_count(), polls + 2u)
    << "the helper parks after one wakeup instead of polling the dead link";
}

TEST_F(LinkWaitableTest, WakesWhenThePeerWrites)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  int ready = 0;
  LinkWaitable waitable(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  ASSERT_GE(transport.native_handle(), 0) << "an open port has a descriptor to watch";
  waitable.watch(transport.native_handle());

  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::milliseconds(50)), RCL_RET_TIMEOUT)
    << "a quiet line must not wake the executor";

  pty.write_byte();

  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  EXPECT_TRUE(waitable.is_ready(wait_set));
  EXPECT_EQ(ready, 0) << "the wakeup runs nothing until the executor executes it";
  waitable.execute(waitable.take_data());
  EXPECT_EQ(ready, 1);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

TEST_F(LinkWaitableTest, WakesAgainAfterTheExecuteAcknowledges)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  int ready = 0;
  LinkWaitable waitable(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable.watch(transport.native_handle());
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  pty.write_byte();
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  waitable.execute(waitable.take_data());
  // The bytes stay unread: the second wakeup must still come, so the executor
  // reads them on the next pass instead of waiting for the next timer tick.
  pty.write_byte();
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);

  waitable.execute(waitable.take_data());
  EXPECT_EQ(ready, 2);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// An edge the executor spends elsewhere must survive to the next wait: the
// first wait below consumes the guard trigger the way rcl_wait does, and no
// execute() follows, standing in for an executor pass that runs another
// entity while this edge waits its turn. The helper parks on the pending
// latch meanwhile, so a dropped edge never fires again.
TEST_F(LinkWaitableTest, AnUnexecutedEdgeSurvivesTheNextWait)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  int ready = 0;
  LinkWaitable waitable(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable.watch(transport.native_handle());
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  pty.write_byte();
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  // No execute() here: the pass above ran something else instead.
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK)
    << "an edge the executor has not run yet must fire again";
  EXPECT_TRUE(waitable.is_ready(wait_set));
  waitable.execute(waitable.take_data());
  EXPECT_EQ(ready, 1);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

TEST_F(LinkWaitableTest, WakesOnHangup)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  waitable.watch(transport.native_handle());
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  pty.close_master();

  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK)
    << "a hung-up line is readable, and the read path reports the fault";
  EXPECT_TRUE(waitable.is_ready(wait_set));
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// A hangup with nothing to read still wakes: the slave closed with no data in
// flight, so poll reports POLLHUP without POLLIN.
TEST_F(LinkWaitableTest, WakesOnHangupWithNothingToRead)
{
  Pty pty;
  std::atomic<int> wakeups{0};
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  waitable.set_on_ready_callback(
    [&wakeups](std::size_t, int) {++wakeups;});
  waitable.watch(pty.master());
  pty.close_slave();

  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);
  expect_one_wakeup_then_park(waitable, wait_set, wakeups);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// An error with nothing to read still wakes: the pipe's read end closed, so
// poll reports POLLERR without POLLIN, the way an unplugged adapter does.
TEST_F(LinkWaitableTest, WakesOnErrorWithNothingToRead)
{
  int pipe_fds[2] = {-1, -1};
  ASSERT_EQ(::pipe(pipe_fds), 0);
  std::atomic<int> wakeups{0};
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  waitable.set_on_ready_callback(
    [&wakeups](std::size_t, int) {++wakeups;});
  waitable.watch(pipe_fds[1]);
  ::close(pipe_fds[0]);
  pipe_fds[0] = -1;

  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);
  expect_one_wakeup_then_park(waitable, wait_set, wakeups);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
  ::close(pipe_fds[1]);
}

// A descriptor closed behind the helper still wakes: its next poll reports
// POLLNVAL. Linux does not wake a poll() that already sleeps on a descriptor
// another thread closes, so the close has to land while the helper is out of
// poll(): an unacknowledged byte parks it there. The bridge never depends on
// this path, since an unplug raises a hangup and a close follows unwatch().
TEST_F(LinkWaitableTest, WakesOnceWhenTheWatchedDescriptorCloses)
{
  Pty pty;
  std::atomic<int> wakeups{0};
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  waitable.set_on_ready_callback(
    [&wakeups](std::size_t, int) {++wakeups;});
  waitable.watch(pty.slave());

  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  // A newline, because the pty is still in canonical mode, where a lone byte
  // is not readable.
  ASSERT_EQ(::write(pty.master(), "\n", 1), 1);
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  await_wakeup(wakeups);
  ASSERT_EQ(wakeups.load(), 1) << "the byte parks the helper outside poll()";

  // Deliberately closed behind the helper without unwatch(): the close is the
  // fault this test injects. The byte goes with the descriptor, so only the
  // close can raise the wakeup that follows the acknowledge.
  pty.close_slave();
  wakeups = 0;
  waitable.execute(waitable.take_data());

  expect_one_wakeup_then_park(waitable, wait_set, wakeups);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// The peer closing mid-handshake drops the session promptly: the hangup wakes
// the receive path, the read reports the fault, and the session lands in
// DISCONNECTED without waiting for a timer pass.
TEST_F(LinkWaitableTest, SessionReachesDisconnectedWithin50MsOfPeerClose)
{
  Pty pty;
  ManualClock clock;
  SessionConfig config;
  int link_fd = -1;
  config.on_port = [&link_fd](int fd) {link_fd = fd;};
  Session session(
    config, clock, clock,
    [&pty]() -> std::unique_ptr<Transport> {
      return std::unique_ptr<Transport>(new TermiosTransport(TermiosOptions{pty.name()}));
    },
    [](const TopicInfo &) {return std::uint8_t{0};});
  ASSERT_GE(link_fd, 0) << "the session publishes the port it opened";
  LinkWaitable waitable(
    rclcpp::contexts::get_global_default_context(), [&session]() {session.receive();});
  waitable.watch(link_fd);
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  const auto closed_at = std::chrono::steady_clock::now();
  pty.close_master();
  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  EXPECT_TRUE(waitable.is_ready(wait_set));
  waitable.execute(waitable.take_data());
  EXPECT_EQ(session.state(), SessionState::kDisconnected);
  EXPECT_LT(
    std::chrono::steady_clock::now() - closed_at, std::chrono::milliseconds(50))
    << "the hangup must wake the receive path instead of waiting for the timer";
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

TEST_F(LinkWaitableTest, StopsWakingAfterUnwatch)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  int ready = 0;
  LinkWaitable waitable(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable.watch(transport.native_handle());
  waitable.unwatch();
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  pty.write_byte();

  EXPECT_EQ(wait_once(wait_set, waitable, std::chrono::milliseconds(100)), RCL_RET_TIMEOUT)
    << "a disarmed waitable must not wake on a descriptor it no longer owns";
  EXPECT_EQ(ready, 0);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// The fake transport has no descriptor, so a link without readiness support
// keeps today's timer-only receive and the waitable stays inert.
TEST_F(LinkWaitableTest, AWatchWithoutADescriptorNeverFires)
{
  int ready = 0;
  LinkWaitable waitable(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable.watch(-1);
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  EXPECT_EQ(wait_once(wait_set, waitable, std::chrono::milliseconds(50)), RCL_RET_TIMEOUT);
  EXPECT_EQ(ready, 0);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// The point of the class is the executor: added to a node, a byte on the
// port must run the callback on the executor's own thread, with no timer and
// no other entity to produce the wakeup.
TEST_F(LinkWaitableTest, AByteRunsTheCallbackOnTheExecutor)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  int ready = 0;
  auto waitable = std::make_shared<LinkWaitable>(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable->watch(transport.native_handle());
  auto node = std::make_shared<rclcpp::Node>("link_waitable_probe");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  node->get_node_waitables_interface()->add_waitable(waitable, group);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  EXPECT_EQ(waitable->watched(), transport.native_handle());
  // The byte lands while the executor waits, which is the production order:
  // a wakeup only exists for the wait it interrupts.
  std::thread writer([&pty]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      pty.write_byte();
    });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (ready == 0 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_once(std::chrono::milliseconds(50));
  }
  writer.join();

  EXPECT_EQ(ready, 1) << "the executor must run the receive path on the byte's wakeup";
  node->get_node_waitables_interface()->remove_waitable(waitable, group);
}

// The transmit kick under the callback-group events executor: the bridge
// fires it from a subscription callback, so this wires the same order under
// the same one-thread executor. A kick the executor never runs leaves the
// transmit to the heartbeat timer, which is the 500 ms stall behind #765.
TEST_F(LinkWaitableTest, TriggerFromASubscriptionRunsTheCallbackUnderEventsCBG)
{
  auto node = std::make_shared<rclcpp::Node>("link_waitable_events_kick");
  std::atomic<int> subscriptions{0};
  std::atomic<int> ready{0};
  auto waitable = std::make_shared<LinkWaitable>(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  // The kick watches no descriptor, exactly as the bridge arms it.
  waitable->watch(-1);
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  node->get_node_waitables_interface()->add_waitable(waitable, group);
  auto sub = node->create_subscription<std_msgs::msg::Empty>(
    "link_waitable_events_kick/in", 10,
    [&subscriptions, &waitable](std_msgs::msg::Empty::SharedPtr) {
      ++subscriptions;
      waitable->trigger();
    });
  rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 1u);
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  auto talker = std::make_shared<rclcpp::Node>("link_waitable_events_talker");
  auto pub = talker->create_publisher<std_msgs::msg::Empty>("link_waitable_events_kick/in", 10);
  // The subscription needs a moment to match before the publish, or the
  // message is lost and the test waits out a match that never comes.
  const auto match_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (pub->get_subscription_count() == 0u &&
    std::chrono::steady_clock::now() < match_deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(pub->get_subscription_count(), 0u) << "the probe subscription must match";
  pub->publish(std_msgs::msg::Empty());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (ready.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  executor.cancel();
  spinner.join();

  EXPECT_EQ(subscriptions.load(), 1) << "the subscription event must still run under the executor";
  EXPECT_EQ(ready.load(), 1) << "the executor must run the transmit kick, not the next timer tick";
  node->get_node_waitables_interface()->remove_waitable(waitable, group);
}

// The receive path under the same executor: a byte on the port must run the
// callback with no timer and no other entity to produce the wakeup. Passing
// here while the kick test fails points at the trigger path rather than at
// waitables as a whole.
TEST_F(LinkWaitableTest, AByteRunsTheCallbackUnderEventsCBG)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  std::atomic<int> ready{0};
  auto waitable = std::make_shared<LinkWaitable>(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable->watch(transport.native_handle());
  auto node = std::make_shared<rclcpp::Node>("link_waitable_events_byte");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  node->get_node_waitables_interface()->add_waitable(waitable, group);
  rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 1u);
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  // The byte lands while the executor waits, which is the production order:
  // a wakeup only exists for the wait it interrupts.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pty.write_byte();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (ready.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  executor.cancel();
  spinner.join();

  // The byte is never drained here, so the helper keeps re-firing while
  // the executor spins: at least one run is what this pins, not exactly
  // one. The single-threaded test above observes exactly one only
  // because it stops spinning after the first.
  EXPECT_GE(ready.load(), 1) << "the executor must run the receive path on the byte's wakeup";
  node->get_node_waitables_interface()->remove_waitable(waitable, group);
}

// A byte that lands before the events executor syncs its groups must
// still run the callback: the port is already open with traffic by the
// time a spinning executor registers, and the edge the helper raised then
// has no callback to report to. Without the replay in
// set_on_ready_callback the pending latch parks the helper forever and
// the link falls back to the timer, which is the #765 stall.
TEST_F(LinkWaitableTest, AByteFromBeforeTheSyncStillRunsUnderEventsCBG)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  std::atomic<int> ready{0};
  auto waitable = std::make_shared<LinkWaitable>(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable->watch(transport.native_handle());
  pty.write_byte();
  // The wait below proves the helper saw the byte before the sync: the
  // guard it fired is what the wait returns on, so the edge is latched
  // behind a callback the executor has not set yet.
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);
  ASSERT_EQ(wait_once(wait_set, *waitable, std::chrono::seconds(5)), RCL_RET_OK);
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
  auto node = std::make_shared<rclcpp::Node>("link_waitable_events_presync");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  node->get_node_waitables_interface()->add_waitable(waitable, group);
  rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 1u);
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (ready.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  executor.cancel();
  spinner.join();

  EXPECT_GE(ready.load(), 1) << "the pre-sync edge must not stay latched behind pending_";
  node->get_node_waitables_interface()->remove_waitable(waitable, group);
}

// The clear is a barrier: a callback already running when it lands must
// finish first, so nothing still touches the executor state the callback
// captured once the clear returns. The trigger below runs the callback on
// its own thread, which is the helper's place in production.
TEST_F(LinkWaitableTest, ClearWaitsForAnInFlightCallback)
{
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  std::mutex gate_mutex;
  std::condition_variable gate;
  bool release = false;
  std::atomic<bool> entered{false};
  waitable.set_on_ready_callback([&](std::size_t, int) {
      entered.store(true);
      std::unique_lock<std::mutex> lock(gate_mutex);
      gate.wait(lock, [&] {return release;});
    });
  std::thread caller([&waitable]() {waitable.trigger();});
  const auto entered_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!entered.load() && std::chrono::steady_clock::now() < entered_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(entered.load()) << "the trigger must reach the callback";
  std::atomic<bool> clearing{false};
  std::atomic<bool> cleared{false};
  std::thread clearer([&waitable, &clearing, &cleared]() {
      clearing.store(true);
      waitable.clear_on_ready_callback();
      cleared.store(true);
    });
  const auto clearing_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!clearing.load() && std::chrono::steady_clock::now() < clearing_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(clearing.load()) << "the clearer must reach the clear";
  // The gate stays shut, so a clear that returns here never waited: the
  // clearer above already runs, so the wait below only stretches past the
  // clear's own return, which cannot come early once the barrier stands.
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_FALSE(cleared.load()) << "the clear must wait out the running callback";
  {
    std::lock_guard<std::mutex> lock(gate_mutex);
    release = true;
  }
  gate.notify_all();
  caller.join();
  clearer.join();
  EXPECT_TRUE(cleared.load()) << "the clear must return once the callback leaves";
}

// A trigger from inside the callback nests two invocations: the inner
// return leaves the count above zero, so only the outer return wakes a
// waiting clear. Counting only the outer run would let a clear slip
// between the two and miss the one still running.
TEST_F(LinkWaitableTest, ANestedTriggerCountsBothInvocations)
{
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  int calls = 0;
  waitable.set_on_ready_callback([&](std::size_t, int) {
      ++calls;
      if (calls == 1) {
        waitable.trigger();
      }
    });
  waitable.trigger();
  EXPECT_EQ(calls, 2) << "the nested trigger must run the callback again";
  waitable.clear_on_ready_callback();
}

TEST_F(LinkWaitableTest, ArmsAgainAfterAnotherWatch)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  waitable.watch(transport.native_handle());
  waitable.unwatch();
  waitable.watch(transport.native_handle());
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  pty.write_byte();

  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  EXPECT_TRUE(waitable.is_ready(wait_set));
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// A waitable with nothing to run would swallow every wakeup and leave the
// link silent with no error, so the constructor refuses it.
TEST_F(LinkWaitableTest, RefusesAWaitableWithNoCallback)
{
  EXPECT_THROW(
    LinkWaitable(rclcpp::contexts::get_global_default_context(), LinkWaitable::ReadyCallback()),
    std::invalid_argument);
}

// A disarm with the helper already idle returns at once: it must not block on
// a poll that is not running, which is the state an armed-then-idle link is
// in when the port closes.
TEST_F(LinkWaitableTest, UnwatchReturnsWhenTheHelperIsIdle)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  waitable.watch(transport.native_handle());
  waitable.unwatch();
  waitable.unwatch();
  EXPECT_EQ(waitable.watched(), -1);
}

// The disarm that matters: the helper is blocked in poll() when the port
// closes, so unwatch must interrupt it and wait for it to leave before the
// descriptor goes away. A wait that returned early would leave the helper
// polling a number the next open hands to somebody else.
TEST_F(LinkWaitableTest, UnwatchInterruptsAHelperParkedInPoll)
{
  Pty pty;
  TermiosTransport transport(TermiosOptions{pty.name()});
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  waitable.watch(transport.native_handle());
  // The helper enters poll() as soon as it sees the watch; this lets it get
  // there before the disarm, which is the ordering the port close takes.
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  const auto started = std::chrono::steady_clock::now();
  waitable.unwatch();
  const auto took = std::chrono::steady_clock::now() - started;

  EXPECT_EQ(waitable.watched(), -1);
  EXPECT_LT(took, std::chrono::seconds(2)) << "the disarm must not wait for a byte";
}

// A watch that replaces one descriptor with another while the helper sleeps
// in poll() on the first: the old readiness must be discarded, or the next
// link would inherit a wakeup that belonged to its predecessor.
TEST_F(LinkWaitableTest, AReplacedDescriptorDiscardsTheOldReadiness)
{
  Pty first;
  Pty second;
  TermiosTransport first_transport(TermiosOptions{first.name()});
  TermiosTransport second_transport(TermiosOptions{second.name()});
  int ready = 0;
  LinkWaitable waitable(
    rclcpp::contexts::get_global_default_context(), [&ready]() {++ready;});
  waitable.watch(first_transport.native_handle());
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  // The first link has bytes when the swap lands, so its readiness is the
  // one the helper sees and must discard.
  first.write_byte();
  waitable.watch(second_transport.native_handle());
  second.write_byte();
  rcl_wait_set_t wait_set = rcl_get_zero_initialized_wait_set();
  ASSERT_EQ(
    rcl_wait_set_init(&wait_set, 0, 1, 0, 0, 0, 0,
    rclcpp::contexts::get_global_default_context()->get_rcl_context().get(),
    rcl_get_default_allocator()), RCL_RET_OK);

  ASSERT_EQ(wait_once(wait_set, waitable, std::chrono::seconds(5)), RCL_RET_OK);
  waitable.execute(waitable.take_data());
  EXPECT_EQ(ready, 1) << "the second link's byte is what wakes the executor";
  EXPECT_EQ(waitable.watched(), second_transport.native_handle());
  EXPECT_EQ(rcl_wait_set_fini(&wait_set), RCL_RET_OK);
}

// The events-executor surface the newer rclcpp requires: one entity, so
// every id takes the same empty data, every readiness reports one wakeup
// of entity zero, and no timers live in the waitable.
TEST_F(LinkWaitableTest, EventsExecutorSurfaceReportsOneEntity)
{
  LinkWaitable waitable(rclcpp::contexts::get_global_default_context(), []() {});
  EXPECT_EQ(waitable.take_data_by_entity_id(0u), nullptr);
  EXPECT_EQ(waitable.take_data_by_entity_id(7u), nullptr);
  std::size_t calls = 0u;
  std::size_t count = 0u;
  int id = -1;
  waitable.set_on_ready_callback([&calls, &count, &id](std::size_t n, int entity) {
      ++calls;
      count = n;
      id = entity;
  });
  waitable.trigger();
  EXPECT_EQ(calls, 1u);
  EXPECT_EQ(count, 1u);
  EXPECT_EQ(id, 0);
  waitable.clear_on_ready_callback();
  waitable.trigger();
  EXPECT_EQ(calls, 1u) << "a cleared callback must not run";
#if RCLCPP_VERSION_MAJOR >= 29
  EXPECT_TRUE(waitable.get_timers().empty());
#endif
}

}  // namespace
}  // namespace test
}  // namespace r2s_bridge

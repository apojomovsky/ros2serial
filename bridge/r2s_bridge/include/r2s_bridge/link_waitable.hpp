// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The link's readiness as an executor entity: a descriptor in, a guard
// condition out, so a byte on the port wakes the executor instead of waiting
// for the next timer pass. One helper thread blocks in poll() and touches
// nothing but its own state, because the rmw wait sets do not offer a
// portable descriptor slot.
#ifndef R2S_BRIDGE__LINK_WAITABLE_HPP_
#define R2S_BRIDGE__LINK_WAITABLE_HPP_

#include <rclcpp/version.h>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace r2s_bridge
{

/// Wakes the executor when the serial descriptor turns readable.
/**
 * The executor waits on one guard condition this class owns; a helper thread
 * blocks in poll() on that condition's wakeup pipe and the link's
 * descriptor, and triggers the condition when the link has bytes or hung up.
 * The ready callback runs on the executor's thread, never on the helper's,
 * so the bridge keeps its one-callback-at-a-time discipline. A watch() of
 * -1 keeps
 * the class inert, which is what a transport with no descriptor gets:
 * exactly the timer-only receive of before.
 */
class LinkWaitable : public rclcpp::Waitable
{
public:
  /// Runs the receive path when the link turns readable, on the executor.
  using ReadyCallback = std::function<void()>;

  /// Creates the waitable and its helper thread.
  /**
   * \param[in] context the context whose guard condition is waited on.
   * \param[in] ready the receive path to run, on the executor's thread.
   * \throws rclcpp::exceptions::RCLError when the guard condition cannot be
   * made, and std::system_error when the wakeup pipe cannot.
   */
  LinkWaitable(const rclcpp::Context::SharedPtr & context, ReadyCallback ready);

  /// Disarms, stops the helper thread and releases the guard condition.
  ~LinkWaitable() override;

  /// Not copyable.
  LinkWaitable(const LinkWaitable &) = delete;

  /// Not assignable.
  LinkWaitable & operator=(const LinkWaitable &) = delete;

  /// Watches a descriptor, or disarms with -1.
  /**
   * The previous descriptor is dropped without closing it: whoever opened it
   * closes it, and unwatch() has already made sure the helper thread no
   * longer reads that number by the time it returns. -1 disarms the same
   * way and leaves the executor's timer the only reader.
   *
   * \param[in] fd the descriptor to watch, or -1 to stop watching.
   */
  void watch(int fd);

  /// Wakes the executor without touching the descriptor.
  /**
   * A ROS-side arrival runs on the executor already, so it cannot wait for
   * the helper thread: it fires the guard condition directly, and the next
   * wait returns with is_ready() true. Thread-safe, like the helper's own
   * wakeups.
   */
  void trigger();

  /// Stops watching, waiting until the helper thread left the descriptor.
  /**
   * Must run before the watched descriptor is closed: once this returns, the
   * helper thread polls nothing but its own wakeup pipe.
   */
  void unwatch();

  /// Adds this waitable's guard condition to the wait set.
  /**
   * Re-fires the condition while an edge is latched but not yet executed,
   * so a pass that runs another entity instead of this waitable never
   * drops the edge the helper already parked on.
   *
   * \param[in] wait_set the wait set to add to.
   */
  void add_to_wait_set(rcl_wait_set_t & wait_set) override;

  /// Whether the guard condition fired in this wait.
  /**
   * \param[in] wait_set the wait set the waitable was added to and waited on.
   * \return True when the condition is set in that wait set.
   */
  bool is_ready(const rcl_wait_set_t & wait_set) override;

  /// Nothing to take: the work is the descriptor, read by the callback.
  /**
   * \return Always null.
   */
  std::shared_ptr<void> take_data() override;

  /// Nothing to take by entity either: the waitable has one entity.
  /**
   * Every entity id takes the same empty data as take_data().
   *
   * \param[in] id ignored: the guard condition is the only entity.
   * \return Always null.
   */
  std::shared_ptr<void> take_data_by_entity_id(std::size_t id) override;

  /// Remembers the callback the events executor runs on readiness.
  /**
   * The waitable has one entity, so every readiness invokes it with a
   * count of one and an entity id of zero. Registering replays an edge
   * the helper already raised, so a readiness from before the sync is
   * not lost behind the pending latch. Executors that poll a wait set
   * never set one.
   *
   * \param[in] callback what runs when the guard condition fires.
   */
  void set_on_ready_callback(std::function<void(std::size_t, int)> callback) override;

  /// Forgets the callback set above.
  /**
   * Waits until no invocation copied from it is still running, so once
   * this returns nothing running touches the state the callback captured.
   * The remover runs this while the executor still stands, which keeps a
   * helper wakeup from outliving the executor it reports to. Never runs on
   * a thread inside the callback itself, which would wait for its own return.
   */
  void clear_on_ready_callback() override;

#if RCLCPP_VERSION_MAJOR >= 29
  /// No timers live in this waitable.
  /**
   * \return Always empty: readiness comes from the guard condition alone.
   */
  std::vector<std::shared_ptr<rclcpp::TimerBase>> get_timers() const override;
#endif

  /// Runs the ready callback and arms the next wakeup.
  /**
   * The condition is rearmed here rather than when it fires, so a byte that
   * arrives during the callback is still noticed.
   *
   * \param[in] data ignored.
   */
  void execute(const std::shared_ptr<void> & data) override;

  /// How many times the helper returned from poll().
  /**
   * A parked helper stops polling, so a test that provokes readiness and
   * then waits can tell parking from spinning by watching this stop growing.
   *
   * \return The helper's poll count.
   */
  std::uint64_t poll_count() const;

  /// The descriptor this waitable waits on, or -1 when disarmed.
  /**
   * It is the session's open port, so a test asserts the node wired the one
   * it opened rather than a number from somewhere else.
   *
   * \return The watched descriptor, or -1.
   */
  int watched() const;

  /// The guard condition this waitable contributes.
  /**
   * \return Always one.
   */
  std::size_t get_number_of_ready_guard_conditions() override;

private:
  void run();
  void wake();
  void drain_wake();
  void notify_ready();
  void call_on_ready();

  rclcpp::GuardCondition::SharedPtr guard_;
  ReadyCallback ready_;
  // Its own mutex: notify_ready() runs with the state mutex held, and the
  // callback must never wait on that lock. The counter tracks invocations
  // running without the lock, so the clear below waits them out instead
  // of racing them.
  std::mutex on_ready_mutex_;
  std::condition_variable on_ready_idle_;
  std::function<void(std::size_t, int)> on_ready_callback_;
  std::size_t in_flight_ = 0u;
  bool pending_ = false;
  std::thread thread_;

  mutable std::mutex mutex_;
  std::condition_variable idle_;
  std::atomic<std::uint64_t> polls_{0};
  int fd_ = -1;
  bool armed_ = false;
  bool quit_ = false;
  bool in_poll_ = false;
  int wake_read_ = -1;
  int wake_write_ = -1;
};

}  // namespace r2s_bridge

#endif  // R2S_BRIDGE__LINK_WAITABLE_HPP_

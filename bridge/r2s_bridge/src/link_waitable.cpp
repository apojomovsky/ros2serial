// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// link waitable: a readable descriptor in, an executor wakeup out.
#include "r2s_bridge/link_waitable.hpp"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace r2s_bridge
{

LinkWaitable::LinkWaitable(const rclcpp::Context::SharedPtr & context, ReadyCallback ready)
: guard_(std::make_shared<rclcpp::GuardCondition>(context)), ready_(std::move(ready))
{
  if (!ready_) {
    throw std::invalid_argument("LinkWaitable: a ready callback is required");
  }
  int pipe_fds[2] = {-1, -1};
  // GCOVR_EXCL_START: a test cannot make the kernel refuse a pipe, and a
  // node without one could never wake the executor at all.
  if (::pipe2(pipe_fds, O_CLOEXEC | O_NONBLOCK) != 0) {
    throw std::system_error(
      errno, std::generic_category(), "LinkWaitable: cannot make the wakeup pipe");
  }
  // GCOVR_EXCL_STOP
  wake_read_ = pipe_fds[0];
  wake_write_ = pipe_fds[1];
  // GCOVR_EXCL_START: a thread that cannot start leaves the node with no
  // receive path, which no test can inject without a failing allocator.
  try {
    thread_ = std::thread([this]() {run();});
  } catch (...) {
    ::close(wake_read_);
    ::close(wake_write_);
    throw;
  }
  // GCOVR_EXCL_STOP
}

LinkWaitable::~LinkWaitable()
{
  {
    std::lock_guard<std::mutex> guard(mutex_);
    quit_ = true;
    armed_ = false;
  }
  wake();
  idle_.notify_all();
  thread_.join();
  ::close(wake_read_);
  ::close(wake_write_);
}

void LinkWaitable::watch(int fd)
{
  unwatch();
  if (fd < 0) {
    return;
  }
  {
    std::lock_guard<std::mutex> guard(mutex_);
    fd_ = fd;
    armed_ = true;
  }
  idle_.notify_all();
}

void LinkWaitable::unwatch()
{
  std::unique_lock<std::mutex> lock(mutex_);
  armed_ = false;
  fd_ = -1;
  // A wakeup the executor never acknowledged dies with the disarm: the next
  // watch() must be able to poll, not wait behind a stale flag.
  pending_ = false;
  // Wait until the helper leaves poll() before returning, so the caller may
  // close the descriptor the moment this does. The wakeup write happens once
  // the lock is dropped, since the helper needs it to notice the disarm.
  const bool polling = in_poll_;
  lock.unlock();
  wake();
  lock.lock();
  if (polling) {
    // Only this class notifies idle_, and it does so after clearing
    // in_poll_ so the predicate never reads false after a spurious wakeup.
    // GCOVR_EXCL_BR_START: the false edge needs a notify no other thread
    // sends, so no test can reach it.
    idle_.wait(lock, [this] {return !in_poll_ || quit_;});
    // GCOVR_EXCL_BR_STOP
  }
}

void LinkWaitable::wake()
{
  const std::uint8_t byte = 1u;
  // A full pipe already holds a wakeup the helper has not read: one is
  // enough, and a short write here only means the same thing.
  (void)::write(wake_write_, &byte, 1);
}

void LinkWaitable::drain_wake()
{
  std::uint8_t bytes[16];
  while (::read(wake_read_, bytes, sizeof bytes) > 0) {
  }
}

void LinkWaitable::notify_ready()
{
  guard_->trigger();
  call_on_ready();
}

void LinkWaitable::trigger()
{
  guard_->trigger();
  call_on_ready();
}

void LinkWaitable::call_on_ready()
{
  std::function<void(std::size_t, int)> callback;
  {
    std::lock_guard<std::mutex> guard(on_ready_mutex_);
    callback = on_ready_callback_;
    ++in_flight_;
  }
  // The guard below returns the count when it leaves scope, even when the
  // call throws, so a throwing callback never wedges the next clear.
  const struct Flight {
    Flight(std::mutex & mutex, std::condition_variable & idle, std::size_t & count)
    : mutex_(mutex), idle_(idle), count_(count) {}
    ~Flight()
    {
      std::lock_guard<std::mutex> guard(mutex_);
      if (--count_ == 0u) {
        idle_.notify_all();
      }
    }
    std::mutex & mutex_;
    std::condition_variable & idle_;
    std::size_t & count_;
  } flight{on_ready_mutex_, on_ready_idle_, in_flight_};
  // One entity wakes at most once per trigger, so the count the events
  // executor reads is always 1 and the entity id is always 0. The call
  // runs without the lock, since the executor must stay free to clear.
  if (callback) {
    callback(1u, 0);
  }
}

void LinkWaitable::run()
{
  std::unique_lock<std::mutex> lock(mutex_);
  for (;; ) {
    idle_.wait(lock, [this] {return quit_ || (armed_ && !pending_);});
    if (quit_) {
      return;
    }
    const int fd = fd_;
    const int wake_fd = wake_read_;
    in_poll_ = true;
    lock.unlock();
    // No timeout: a quiet line costs nothing until a byte, a hangup or a
    // disarm arrives.
    pollfd fds[2] = {{wake_fd, POLLIN, 0}, {fd, POLLIN, 0}};
    // A -1 return leaves every revents clear, so the loop polls again
    // instead of treating an interruption as readiness.
    (void)::poll(fds, 2u, -1);
    ++polls_;
    lock.lock();
    in_poll_ = false;
    idle_.notify_all();
    if (quit_) {
      return;
    }
    // The wakeup is drained before the state is read, so a disarm that
    // arrived while poll() slept is seen below rather than a loop later.
    if ((fds[0].revents & POLLIN) != 0) {
      drain_wake();
    }
    // A disarm, or a watch of another descriptor, happened while poll()
    // slept: that readiness belongs to a link this loop no longer owns,
    // and crediting it to the next one would wake on a byte it never had.
    // GCOVR_EXCL_BR_START: one edge of this test opens only when the
    // helper's poll returns in the instant a watch or disarm lands, which
    // a test cannot place; the swap test covers the outcome, not the race.
    if (!armed_ || fd != fd_) {
      continue;
    }
    // GCOVR_EXCL_BR_STOP
    // A hangup or error is readability for the receive path: its read
    // reports the fault and the session closes the link. The condition
    // persists, so the pending latch parks the helper on it instead of
    // polling again at once, which is the spin a closed slave or an
    // unplugged adapter caused while only POLLIN counted.
    if ((fds[1].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) != 0) {
      // The bytes stay in the kernel queue, so the descriptor reports
      // readable while the executor has not drained it: pending_ keeps the
      // helper from spinning on the same readiness until it does.
      pending_ = true;
      notify_ready();
    }
  }
}

void LinkWaitable::add_to_wait_set(rcl_wait_set_t & wait_set)
{
  {
    std::lock_guard<std::mutex> guard(mutex_);
    // A latched edge outlives its trigger: each wait spends the guard even
    // when the executor runs another entity on that pass instead of this
    // waitable. The helper stays parked on pending_ meanwhile, so without
    // this the edge would never fire again. Re-firing turns the edge into
    // the level the next wait still sees; execute() clears pending_ and
    // drops the level once the callback has run.
    if (armed_ && pending_) {
      guard_->trigger();
    }
  }
  // GCOVR_EXCL_START: the wait set is the executor's own, sized from the
  // same count this class reports, so the add cannot refuse its entry.
  const rcl_ret_t status = rcl_wait_set_add_guard_condition(
    &wait_set, &guard_->get_rcl_guard_condition(), nullptr);
  if (status != RCL_RET_OK) {
    throw std::runtime_error("LinkWaitable: cannot add its guard condition to the wait set");
  }
  // GCOVR_EXCL_STOP
}

bool LinkWaitable::is_ready(const rcl_wait_set_t & wait_set)
{
  const rcl_guard_condition_t * mine = &guard_->get_rcl_guard_condition();
  for (std::size_t index = 0; index < wait_set.size_of_guard_conditions; ++index) {
    if (wait_set.guard_conditions[index] == mine) {
      return true;
    }
  }
  return false;
}

std::shared_ptr<void> LinkWaitable::take_data()
{
  return nullptr;
}

std::shared_ptr<void> LinkWaitable::take_data_by_entity_id(std::size_t id)
{
  (void)id;
  return take_data();
}

void LinkWaitable::set_on_ready_callback(std::function<void(std::size_t, int)> callback)
{
  {
    std::lock_guard<std::mutex> guard(on_ready_mutex_);
    on_ready_callback_ = std::move(callback);
  }
  bool replay = false;
  {
    std::lock_guard<std::mutex> guard(mutex_);
    replay = armed_ && pending_;
  }
  // The helper raises readiness on its own thread, so an edge can land
  // before the executor registers: the port is already open with traffic
  // by the time a spinning executor syncs its groups. A wait-set executor
  // picks that edge up on its next wait, but an events executor only runs
  // what the callback reports, and the callback was null for that edge.
  // Without this replay pending_ stays latched and the helper parks
  // forever, so the link falls back to the timer. A duplicate with an
  // event already queued only reruns an idempotent receive or transmit.
  if (replay) {
    notify_ready();
  }
}

void LinkWaitable::clear_on_ready_callback()
{
  std::unique_lock<std::mutex> lock(on_ready_mutex_);
  on_ready_callback_ = nullptr;
  // An invocation already past the copy above runs without the lock, so
  // this waits until it leaves before returning.
  on_ready_idle_.wait(lock, [this] {return in_flight_ == 0u;});
}

#if RCLCPP_VERSION_MAJOR >= 29
std::vector<std::shared_ptr<rclcpp::TimerBase>> LinkWaitable::get_timers() const
{
  return {};
}
#endif

void LinkWaitable::execute(const std::shared_ptr<void> & data)
{
  (void)data;
  // The callback drains the link, so the next wakeup waits until it returns:
  // the helper stays parked while the executor is inside the receive path.
  ready_();
  {
    std::lock_guard<std::mutex> guard(mutex_);
    pending_ = false;
  }
  idle_.notify_all();
}

int LinkWaitable::watched() const
{
  std::lock_guard<std::mutex> guard(mutex_);
  return fd_;
}

std::uint64_t LinkWaitable::poll_count() const
{
  return polls_.load();
}

std::size_t LinkWaitable::get_number_of_ready_guard_conditions()
{
  return 1u;
}

}  // namespace r2s_bridge

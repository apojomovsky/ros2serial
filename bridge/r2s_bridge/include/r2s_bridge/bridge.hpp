// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The host bridge node, one instance per serial port. Parameters are declared
// on construction so `ros2 param` can list and set them before a link exists;
// a Router owned here moves the traffic, woken by the port's readiness and
// timed on a one-shot timer armed for the next real deadline.
#ifndef R2S_BRIDGE__BRIDGE_HPP_
#define R2S_BRIDGE__BRIDGE_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include "r2s_bridge/clock.hpp"
#include "r2s_bridge/link_waitable.hpp"
#include "r2s_bridge/ros_clock.hpp"
#include "r2s_bridge/router.hpp"
#include "r2s_bridge/session.hpp"

namespace r2s_bridge
{

/// The host bridge node, one instance per serial port.
/**
 * Parameters are declared on construction so `ros2 param` can list and set
 * them before a link exists; a Router owned here moves the traffic, timed
 * work running on a one-shot timer armed for the next real deadline.
 * Threading: every entity lives on the node's default mutually exclusive
 * callback group, so single and multi-threaded executors and component
 * containers alike run one bridge callback at a time. The router and the
 * session serialize the polls, the readiness and ROS arrivals against
 * each other on their own recursive locks, and a small mutex below guards
 * the diagnostics edge.
 */
class Bridge : public rclcpp::Node
{
public:
  /// The safety ceiling: the timer never sleeps longer than this.
  static constexpr std::chrono::seconds kTimerCeiling{1};
  /// Starts the node and declares its parameters.
  /**
   * Opens the serial port named by the parameters and reads the steady
   * clock, the same defaults the protected constructor takes.
   *
   * \param[in] options the node options.
   */
  explicit Bridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Destroys the node and its router.
  ~Bridge() override;

  /// The poll entry the wall timer calls.
  /**
   * Polls the router and emits one /diagnostics message when the period
   * elapses, or when the link enters or leaves CONNECTED. Public so
   * tests drive it without waiting on the timer.
   */
  void poll();

  /// The readiness entity the executor waits on beside the timer.
  /**
   * One per node: it watches the port the router opened and runs the
   * receive half when a byte arrives. Public so a test proves the node
   * wired its port to it.
   *
   * \return The waitable, never null.
   */
  const std::shared_ptr<LinkWaitable> & link_waitable() const;

  /// The next time timed work is due.
  /**
   * The earliest of the router's deadline and the /diagnostics period.
   * The timer arms for this, capped by the ceiling above.
   *
   * \return The earliest due time, or empty when nothing is due.
   */
  std::optional<std::chrono::nanoseconds> next_deadline() const;

  /// Maps a deadline to the one-shot delay, capped by the ceiling.
  /**
   * Overdue deadlines fire at once, with a positive floor so the rcl
   * timer always has a nonzero period.
   *
   * \param[in] now the time to measure from.
   * \param[in] deadline the earliest due work.
   * \return The delay to arm, between the floor and the ceiling.
   */
  static std::chrono::nanoseconds clamp_delay(
    std::chrono::nanoseconds now, std::chrono::nanoseconds deadline);

protected:
  /// Starts the node over a scripted link and a test clock.
  /**
   * Tests drive the node without a serial port or wall-clock time: an
   * empty factory opens the serial port named by the parameters instead,
   * and the clock must outlive the node, since the router reads it.
   *
   * \param[in] options the node options.
   * \param[in] open the port factory, or empty for the serial port.
   * \param[in] clock the steady clock for pacing and timers.
   */
  Bridge(
    const rclcpp::NodeOptions & options, TransportFactory open, const Clock & clock);

  /// Publishes one /diagnostics message.
  /**
   * Virtual so tests inject a failure.
   *
   * \param[in] message the array to publish.
   */
  virtual void publish_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & message);

private:
  /// Arms the one-shot timer for the next deadline, capped by the ceiling.
  void arm_timer();

  /// Tracks the port the session opened, for the waitable.
  /**
   * The session publishes the descriptor on every open and -1 on every
   * close, on the thread that polls it, so the waitable never watches a
   * number the session already handed to somebody else.
   *
   * \param[in] fd the open port's descriptor, or -1.
   */
  void on_port(int fd);

  /// Runs the receive half when the port turns readable.
  void on_readable();

  /// Runs the transmit half when ROS-side work arrives.
  void on_ros_work();

  const Clock & clock_;
  RosClock ros_clock_;
  // Before the router, so the router's destructor joins the action waker
  // before this guard condition can be destroyed from under it.
  std::shared_ptr<LinkWaitable> kick_;
  std::unique_ptr<Router> router_;
  std::shared_ptr<LinkWaitable> link_;
  // Guards link_fd_, last_diagnostics_ and last_connected_ below. A leaf
  // lock: never held across a router, timer or waitable call, so it never
  // orders against the router and session locks.
  mutable std::mutex mutex_;
  int link_fd_ = -1;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::string diagnostics_hardware_id_;
  std::chrono::nanoseconds last_diagnostics_{0};
  // Whether the last poll saw the link connected: a flip publishes one
  // /diagnostics at once, in addition to the period above.
  bool last_connected_ = false;
};

}  // namespace r2s_bridge

#endif  // R2S_BRIDGE__BRIDGE_HPP_

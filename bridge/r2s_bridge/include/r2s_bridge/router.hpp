// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The link between the MCU's topics and the ROS graph: generic publishers
// and subscriptions under the announced names, paced host-to-MCU traffic,
// and converted payloads both ways. A thin shell over Session, Converter
// and Scheduler; the node only owns it and polls it.
#ifndef R2S_BRIDGE__ROUTER_HPP_
#define R2S_BRIDGE__ROUTER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "r2s_bridge/scheduler.hpp"
#include "r2s_bridge/session.hpp"

namespace r2s_bridge
{

/// Converts packed wire payloads to serialized CDR.
class Converter;

/// Where the router logs: tests capture the sink.
/**
 * Production forwards it to the node logger with its severity.
 */
using LogSink = std::function<void(SessionLog, const std::string &)>;

/// The node interfaces the service proxies need beyond topics.
/**
 * Base for the rcl handle behind the service server, graph for generic
 * clients, services to register a generic service where the distro has
 * one. All null skips the service proxies with a precise log, while
 * topics keep routing.
 */
struct NodeServiceInterfaces
{
  /// The rcl handle behind the servers.
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base;
  /// The graph behind the clients.
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph;
  /// The registry behind the servers.
  rclcpp::node_interfaces::NodeServicesInterface::SharedPtr services;
};

/// One topic's host endpoint QoS override ([SES-31]).
struct QosOverride
{
  bool reliable = false;  ///< True for reliable, false for best effort.
  bool transient_local = false;  ///< True for transient local durability.
};

/// One names.allow entry: the announced endpoint it permits.
struct NameAllowEntry
{
  /// Builds the entry the parser keeps.
  /**
   * Takes each field by value and moves it in, so the vector holds the
   * entry without copying it again.
   *
   * \param[in] in_direction pub, sub, srv, cli or act.
   * \param[in] in_name the announced name, as announced.
   * \param[in] in_type the announced type name.
   */
  NameAllowEntry(std::string in_direction, std::string in_name, std::string in_type)
  : direction(std::move(in_direction)), name(std::move(in_name)), type(std::move(in_type)) {}
  std::string direction;  ///< pub, sub, srv, cli or act.
  std::string name;  ///< The announced name, as announced.
  std::string type;  ///< The announced type name.
};

/// The bridge parameters behind the pacing (docs/00-design.md, E4).
struct RouterParams
{
  double rate_default_hz = 0.0;  ///< The default send rate, 0 for none.
  std::map<std::string, double> rate_limits;  ///< Per-topic send rates.
  std::map<std::string, QosOverride> qos_overrides;  ///< Per-topic QoS.
  /// Announced endpoints the bridge serves; empty allows all.
  std::vector<NameAllowEntry> names_allow;
  int tx_budget_pct = 50;  ///< The link share for host-to-MCU traffic.
  std::size_t qos_depth = 10;  ///< The endpoint queue depth.
  int baud = 115200;  ///< Bits per second.
  /// MCU parameter declares over the life of the bridge; the cap stops new ones.
  std::size_t max_mcu_params = 255;
};

/// Parses "<topic>=<hz>" entries.
/**
 * A malformed entry is reported through the sink and skipped, and a
 * negative rate is malformed too.
 *
 * \param[in] entries the "<topic>=<hz>" lines to parse.
 * \param[in] sink where to report malformed entries.
 * \return The parsed per-topic rates.
 */
std::map<std::string, double> parse_rate_overrides(
  const std::vector<std::string> & entries,
  const LogSink & sink);

/// Parses "<topic>=reliable|best_effort[,transient_local]" entries ([SES-31]).
/**
 * \param[in] entries the qos.overrides lines to parse.
 * \return The parsed per-topic QoS overrides.
 * \throws std::invalid_argument naming a malformed entry or unknown option.
 */
std::map<std::string, QosOverride> parse_qos_overrides(
  const std::vector<std::string> & entries);

/// Parses "<direction>:<name>:<type>" names.allow entries ([SES-42]).
/**
 * The direction is pub, sub, srv, cli or act; the name is relative and not
 * reserved; the type is a ROS type name. An empty list allows everything.
 *
 * \param[in] entries the names.allow lines to parse.
 * \return The parsed allow entries, in order.
 * \throws std::invalid_argument naming a malformed entry.
 */
std::vector<NameAllowEntry> parse_names_allow(
  const std::vector<std::string> & entries);

/// Routes one link.
/**
 * Safe under multi-threaded executors: one recursive mutex guards the
 * session, the pacer and the routes, held across every session call so
 * the session's event handlers reenter on the same thread; the converter
 * is thread-safe on its own lock.
 */
class Router
{
public:
  /// Starts the routes over one link.
  /**
   * session_config carries the H4 link timing; the pacing params above are
   * the RouterParams. mcu_sink carries the MCU's own log lines ([LOG-1])
   * and defaults to the log sink. node_params carries the interface the
   * parameters layer (X5) declares the MCU's parameters on; null skips it.
   *
   * \param[in] topics the node topics interface for the endpoints.
   * \param[in] open the port factory.
   * \param[in] clock the steady clock for pacing and timers.
   * \param[in] ros_clock the ROS clock for CORRECTION stamps.
   * \param[in] params the pacing parameters.
   * \param[in] sink where the router logs.
   * \param[in] session_config the H4 link timing.
   * \param[in] mcu_sink where the MCU log lines go.
   * \param[in] node_params the parameters interface, or null to skip it.
   * \param[in] node_services the service interfaces, or nulls to skip them.
   * \throws std::invalid_argument on a nonsense param (no QoS depth, a
   * budget outside 0 to 100, no baud, a negative default rate) or a
   * missing log sink.
   */
  Router(
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics, TransportFactory open,
    const Clock & clock, const Clock & ros_clock, RouterParams params, LogSink sink,
    SessionConfig session_config = SessionConfig(), LogSink mcu_sink = LogSink(),
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_params = nullptr,
    NodeServiceInterfaces node_services = NodeServiceInterfaces());

  /// Destroys the router and its routes.
  ~Router();

  /// Not copyable.
  Router(const Router &) = delete;

  /// Advances the session and flushes due host-to-MCU frames.
  void poll();

  /// Handles what arrived on the link and runs no timer.
  /**
   * The readiness wakeup's entry: the receive half alone, so a byte on a
   * quiet line costs its frames and nothing of the pacer, the repairs or
   * the diagnostics. One pass moves at most the session's bounded frames,
   * bytes and time, then reports the remainder below. It takes the same
   * lock as poll(), so the two never interleave even on separate
   * executor threads.
   *
   * \return Whether the link produced work; false means the executor may
   * sleep until the next readiness or timer.
   */
  bool receive();

  /// Whether the last receive pass stopped on its bound with work left.
  /**
   * True until the next receive() or poll() runs. The node re-arms its
   * wakeup while this holds, so the remainder is picked up without waiting
   * for new bytes.
   *
   * \return True when another receive pass is owed.
   */
  bool receive_pending() const;

  /// Serves what arrived from ROS and runs no link timers.
  /**
   * The ROS-side wakeup's entry: the takes, the pumps and the pacer drain,
   * so a message, call or goal on an idle link leaves on the kick instead
   * of the next timer pass. The timer still runs it as a backstop. It
   * takes the same lock as poll(), so the two never interleave even on
   * separate executor threads.
   */
  void transmit();

  /// Kicks the transmit path when ROS-side work arrives.
  /**
   * Set once by the node, before any route exists: the subscription and
   * service callbacks and the action waker call it after queueing work.
   * Empty by default, which keeps the timer the only driver.
   *
   * \param[in] kick what runs the transmit half on the executor's thread.
   */
  void set_kick(std::function<void()> kick);

  /// The next time timed work is due.
  /**
   * The earliest of the session's deadline, the pacer's next permit, the
   * service and action call timeouts, and the route, service and action
   * repairs. A call awaiting its ROS answer re-polls on a short quantum,
   * since no event announces the answer. EAGAIN-blocked bytes set none:
   * they ride the next receive, transmit or ceiling pass. Absolute, in the
   * steady clock's domain.
   *
   * \return The earliest due time, or empty when nothing is due.
   */
  std::optional<std::chrono::nanoseconds> next_deadline() const;


  /// One announced topic's H8 values.
  /**
   * The announced name and direction, the host's TOPIC_STATUS verdict for
   * it ([CTL-13]), the MCU-to-host frames it skipped ([FRM-15]), the
   * host-to-MCU payloads the pacer dropped ([SES-26], [SES-30]), the ones
   * dropped while not connected ([SES-36]), and the converted frames a
   * failed serialized publish dropped instead of aborting. The direction
   * the topic never uses reads 0. Every announced
   * topic is listed in announcement order, including one the host
   * refused: its verdict says why it carries no traffic.
   */
  struct TopicDiagnostics
  {
    std::uint8_t topic_id = 0;  ///< The wire id.
    std::string topic_name;  ///< The announced topic name.
    bool device_to_host = true;  ///< True when the MCU publishes the topic.
    std::uint8_t status = 0;  ///< The host verdict [CTL-13].
    std::uint32_t seq_gaps = 0;  ///< Skipped MCU-to-host frames [FRM-15].
    std::size_t dropped = 0;  ///< Pacer-dropped host-to-MCU payloads.
    /// Host-to-MCU payloads dropped while not connected [SES-36].
    /**
     * Queued while the session was not CONNECTED, so the drain counted
     * them instead of sending them stale after READY. Separate from the
     * pacer drops above.
     */
    std::size_t not_connected_dropped = 0;
    /// Converted device-to-host frames the serialized publish refused.
    /**
     * Logged and counted instead of aborting.
     */
    std::size_t publish_failures = 0;
    /// MCU error report counts naming this topic id ([ERR-6]).
    /**
     * Slot 0 carries code 1 through slot 5 code 6. Zeros when no report
     * named this id.
     */
    std::array<std::uint64_t, 6> mcu_errors{};
    /// Whether the verdict is ok but no route serves the topic.
    /**
     * The endpoint creation failed and later polls keep retrying it.
     * False for refused topics, which correctly serve nothing, and once
     * a retry heals the route.
     */
    bool route_missing = false;
    /// Why the route is missing, meaningful only when route_missing holds.
    std::string route_error;
    std::string reliability;  ///< The effective reliability [SES-31].
    std::string durability;  ///< The effective durability [SES-31].
  };

  /// One announced service's H8 values.
  /**
   * The walk index, the announced name, the SVR-2 role, the host's
   * SVC_STATUS verdict for it, and whether the verdict is ok but no route
   * serves it. Every announced service is listed in announcement order,
   * including one the host refused: its verdict says why it carries no
   * traffic.
   */
  struct ServiceDiagnostics
  {
    std::uint8_t index = 0;  ///< The walk index.
    std::string service_name;  ///< The announced service name.
    bool mcu_serves = true;  ///< True when the MCU serves the service.
    std::uint8_t status = 0;  ///< The host verdict [SVR-7].
    /// Whether the verdict is ok but no route serves the service.
    bool route_missing = false;
    /// Why the route is missing, meaningful only when route_missing holds.
    std::string route_error;
  };

  /// One announced action's H8 values.
  /**
   * The walk index, the announced name, the host's ACT_STATUS verdict for
   * it, and whether the verdict is ok but no route serves it. Every
   * announced action is listed in announcement order, including one the
   * host refused: its verdict says why it carries no traffic.
   */
  struct ActionDiagnostics
  {
    std::uint8_t index = 0;  ///< The walk index.
    std::string action_name;  ///< The announced action name.
    std::uint8_t status = 0;  ///< The host verdict [ACT-7].
    /// Whether the verdict is ok but no route serves the action.
    bool route_missing = false;
    /// Why the route is missing, meaningful only when route_missing holds.
    std::string route_error;
  };

  /// The H8 snapshot.
  /**
   * link state is one of disconnected, boot_wait, handshaking or
   * connected; the time sync values are real once a CORRECTION anchors
   * the estimator, and read 0 with available false before that.
   */
  struct Diagnostics
  {
    std::string link_state;  ///< The session state name.
    /// Whether the boot wait ran out with no HELLO on this open.
    /**
     * Per open, cleared on every open and set when the wait's deadline
     * passes, so it reports whether the completed handshake started
     * through the wait's expiry.
     */
    bool boot_wait_expired = false;
    /// When the link last entered connected, in steady-clock nanoseconds.
    /**
     * Zero before the first handshake. The bridge renders it only while
     * connected, so a stale time never reads as a fresh transition.
     */
    std::int64_t connected_at_ns = 0;
    std::string mcu_node_name;  ///< The MCU node name the HELLO carried.
    std::uint32_t session_token = 0;  ///< The session token [SES-19].
    std::uint32_t resets = 0;  ///< HELLOs accepted while connected.
    /// Whether a reset storm holds the re-handshake.
    /**
     * True from the reset past max_resets_per_minute in the last 60 s
     * until the backoff expires ([SES-37]).
     */
    bool reset_hold = false;
    /// How long the reset hold still waits, in milliseconds.
    /**
     * Zero when no hold is active ([SES-37]).
     */
    std::int64_t reset_hold_remaining_ms = 0;
    /// ROS endpoints created over the life of the bridge.
    /**
     * Past the first handshake at most 60 per rolling minute; the excess
     * waits without a route until the budget refills ([SES-39]).
     */
    std::uint64_t endpoint_creations = 0;
    /// Control frames a newer frame of the same slot replaced.
    /**
     * While the link could not take bytes ([SES-33]).
     */
    std::uint32_t control_coalesced = 0;
    std::uint8_t protocol_version = 0;  ///< The negotiated wire version.
    /// Currently tracked MCU parameters, stale read-only names included.
    std::size_t mcu_params = 0;
    /// MCU parameter declares over the life of the bridge.
    std::size_t mcu_params_lifetime = 0;
    /// The lifetime cap MCU parameter declares stop at.
    std::size_t max_mcu_params = 0;
    /// Whether the lifetime cap has refused a name yet.
    bool mcu_params_capped = false;
    /// The full text of the latest refused HELLO, empty when none is active.
    std::string handshake_refused;
    McuCounters mcu_counters;  ///< The heartbeat counters [HB-2].
    /// Running MCU error report sums per code ([ERR-6]).
    /**
     * Slot 0 carries code 1 through slot 5 code 6, counting targeted
     * and untargeted reports alike. Zeros before the first report.
     */
    std::array<std::uint64_t, 6> mcu_error_sums{};
    std::vector<TopicDiagnostics> topics;  ///< One entry per announced topic.
    std::vector<ServiceDiagnostics> services;  ///< One entry per announced service.
    std::vector<ActionDiagnostics> actions;  ///< One entry per announced action.
    bool time_sync_available = false;  ///< Whether a correction is anchored.
    std::int64_t time_offset_ns = 0;  ///< The fitted offset.
    std::int16_t time_drift_ppm = 0;  ///< The fitted drift.
    std::int64_t time_round_trip_ns = 0;  ///< The latest round trip.
  };

  /// How many publishers the router serves.
  /**
   * \return The device-to-host route count.
   */
  std::size_t publisher_count() const;

  /// How many subscriptions the router serves.
  /**
   * \return The host-to-device route count.
   */
  std::size_t subscription_count() const;

  /// The negotiated QoS of one routed topic.
  /**
   * For tests and the H8 diagnostics. Empty when the topic is not routed.
   *
   * \param[in] topic_id whose QoS to report.
   * \return The negotiated QoS, or empty.
   */
  std::optional<rclcpp::QoS> endpoint_qos(std::uint8_t topic_id) const;

  /// Pacer drops for one MCU topic id, for the H8 diagnostics.
  /**
   * \param[in] topic_id whose drops to count.
   * \return How many payloads the pacer dropped.
   */
  std::size_t dropped(std::uint8_t topic_id) const;

  /// Drops while not connected for one MCU topic id, for the H8 diagnostics.
  /**
   * \param[in] topic_id whose drops to count.
   * \return How many payloads the disconnected drain dropped.
   */
  std::size_t not_connected_dropped(std::uint8_t topic_id) const;

  /// Queued frames for one MCU topic id.
  /**
   * The H8 test waits for every scripted message to arrive through this
   * before it checks the drops.
   *
   * \param[in] topic_id whose queue to count.
   * \return How many frames wait.
   */
  std::size_t queued(std::uint8_t topic_id) const;

  /// The H8 values after scripted losses and errors, for /diagnostics.
  /**
   * \return The snapshot.
   */
  Diagnostics diagnostics() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace r2s_bridge

#endif  // R2S_BRIDGE__ROUTER_HPP_

// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The host side of the session: boot wait, handshake and reset rules
// (spec/protocol.md, section 8.2). A plain C++ class over Transport and Clock,
// so tests drive it with the fake transport and the manual clock.
#ifndef R2S_BRIDGE__SESSION_HPP_
#define R2S_BRIDGE__SESSION_HPP_

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "r2s/r2s_topics.h"

#include "r2s_bridge/clock.hpp"
#include "r2s_bridge/transport.hpp"

namespace r2s_bridge
{

/// The states of the section 8.2 diagram.
/**
 * DISCONNECTED owns opening the port; BOOT_WAIT owns the wait for an
 * unsolicited HELLO after the open.
 */
enum class SessionState : std::uint8_t
{
  kDisconnected,  ///< Opening the port.
  kBootWait,  ///< Recording HELLOs without sending, until the wait expires.
  kHandshaking,  ///< Exchanging handshake frames.
  kConnected,  ///< Routing traffic.
};

/// Severity of a SessionEvents::log or mcu_log call.
/**
 * The bridge maps these to its loggers with the same severity.
 */
enum class SessionLog : std::uint8_t
{
  kError,  ///< An error.
  kWarning,  ///< A warning.
  kInfo,  ///< An informational message.
  kDebug,  ///< A debug message.
  kFatal,  ///< A fatal error.
};

// The TOPIC_STATUS verdicts ([CTL-13]): 3 names a topic the bridge cannot
// serve yet, when two announced topics claim one name; H7 detects it.
/// The topic announced cleanly.
constexpr std::uint8_t kTopicStatusOk = 0u;
/// The type does not load from the installed packages.
constexpr std::uint8_t kTopicStatusUnknownType = 1u;
/// The installed hash differs from the announced one.
constexpr std::uint8_t kTopicStatusHashMismatch = 2u;
/// Two announced topics claim one name, undetected until H7 [CTL-13].
constexpr std::uint8_t kTopicStatusNameConflict = 3u;

/// One announced topic, as the TOPIC frame carries it.
/**
 * The flags are the wire bits ([CTL-4]); H5 checks the hash and H7 routes
 * the traffic.
 */
struct TopicInfo
{
  std::uint8_t topic_id = 0;  ///< The wire id.
  std::uint8_t flags = 0;  ///< The wire bits [CTL-4].
  std::array<std::uint8_t, 8> type_hash{};  ///< The announced type hash.
  std::string type_name;  ///< The announced type name.
  std::string topic_name;  ///< The announced topic name.
  /// The host's TOPIC_STATUS verdict for this topic.
  /**
   * One of the codes above. H7 forwards only topics with 0. It is the
   * host's answer, not the MCU's announcement, so it never decides
   * whether two tables match.
   */
  std::uint8_t status = kTopicStatusOk;

  /// True when the MCU publishes the topic, false when it subscribes.
  /**
   * \return Whether the direction bit is clear.
   */
  bool device_to_host() const
  {
    return (flags & 0x01u) == 0u;
  }

  /// True when the topic packs float64s as binary32.
  /**
   * \return Whether the narrow bit is set.
   */
  bool narrow() const
  {
    return (flags & R2S_TOPIC_FLAG_NARROW) != 0u;
  }

  /// True when the topic keeps only the newest payload.
  /**
   * \return Whether the keep-latest bit is set.
   */
  bool keep_latest() const
  {
    return (flags & 0x04u) != 0u;
  }

  /// True when the topic travels on the reliable channel.
  /**
   * \return Whether the reliable bit is set.
   */
  bool reliable() const
  {
    return (flags & 0x08u) != 0u;
  }

  /// Two announcements match when every field matches.
  /**
   * \param[in] other the announcement to compare.
   * \return True when every field matches.
   */
  bool operator==(const TopicInfo & other) const
  {
    return topic_id == other.topic_id && flags == other.flags && type_hash == other.type_hash &&
           type_name == other.type_name && topic_name == other.topic_name;
  }

  /// Two announcements differ when any field differs.
  /**
   * \param[in] other the announcement to compare.
   * \return True when any field differs.
   */
  bool operator!=(const TopicInfo & other) const
  {
    return !(*this == other);
  }
};

/// The MCU heartbeat counters ([HB-2]), kept for the diagnostics ticket (H8).
struct McuCounters
{
  std::uint16_t rx_frames = 0;  ///< Frames accepted.
  std::uint16_t crc_errors = 0;  ///< Frames dropped for a bad CRC.
  std::uint16_t rx_overflows = 0;  ///< Frames dropped for the buffer bound.
  std::uint16_t dropped_frames = 0;  ///< Every frame dropped, whichever rule.
  /// Two counter sets match when every counter matches.
  /**
   * \param[in] other the counters to compare.
   * \return True when every counter matches.
   */
  bool operator==(const McuCounters & other) const
  {
    return rx_frames == other.rx_frames && crc_errors == other.crc_errors &&
           rx_overflows == other.rx_overflows && dropped_frames == other.dropped_frames;
  }
  /// Two counter sets differ when any counter differs.
  /**
   * \param[in] other the counters to compare.
   * \return True when any counter differs.
   */
  bool operator!=(const McuCounters & other) const
  {
    return !(*this == other);
  }
};

/// Timing of the state machine.
/**
 * The spec fixes the handshake cadence; the parameters below default to
 * the bridge parameters of the same name.
 */
struct SessionConfig
{
  int reconnect_period_ms = 1000;  ///< Delay before reopening the port.
  int boot_wait_ms = 2500;  ///< Transmit-silent wait after open; the walk starts at its expiry.
  int heartbeat_period_ms = 500;  ///< Delay between heartbeats.
  int link_timeout_ms = 2000;  ///< Silence that drops a connected link.
  /// Resets per rolling minute before the handshake holds [SES-37].
  /**
   * A HELLO past this many resets in the last 60 s holds the re-handshake
   * with exponential backoff instead of walking at once. At least 1.
   */
  int max_resets_per_minute = 10;
  /// Walk caps (spec/protocol.md, [SES-44]).
  /**
   * The most DECLAREs the host collects in one handshake per walk.
   * Each is at least 1 and at most 255.
   */
  int max_params = 255;
  int max_services = 255;
  int max_actions = 255;
  /// The MCU node name this bridge serves; empty allows any.
  /**
   * When set, a HELLO carrying another node name is refused with an
   * error and reported in /diagnostics ([SES-47]).
   */
  std::string expected_node_name;
  /// Time sync (spec/protocol.md, section 8.3).
  /**
   * PINGs after READY and the estimator behind the CORRECTIONs. A period
   * outside 1 to 5000 ms throws, because SES-25 needs a correction at
   * least every 5 s.
   */
  bool time_sync_enabled = true;
  int time_sync_period_ms = 5000;  ///< Delay between PINGs, 1 to 5000 ms.
  /// MCU log lines per steady second ([LOG-6]).
  /**
   * Past this many lines in one second the session drops the rest and
   * reports the count with the next second's first line. At least 1, or 0
   * for no limit.
   */
  int mcu_log_max_lines_per_sec = 20;
  /// The port's descriptor, or -1 when the link has none.
  /**
   * Called on every open and close so the receiver can wait on readiness
   * instead of sampling. -1 means the link cannot say when it has bytes,
   * which leaves the timer as its only reader.
   */
  std::function<void(int)> on_port = [](int) {};
};

/// Opens the port.
/**
 * Returns the transport, or null when the port is not there yet; the
 * session tries again every reconnect_period_ms. May throw, which counts
 * as a failed open.
 */
using TransportFactory = std::function<std::unique_ptr<Transport>()>;

/// Answers one announced topic with its TOPIC_STATUS verdict.
/**
 * One of the codes above. type_support.hpp loads the verdict from the
 * installed type support; tests script it.
 */
using TopicResolver = std::function<std::uint8_t(const TopicInfo &)>;

/// Maps an announced name to the ROS name it claims.
/**
 * The bridge passes its remapping-aware expansion; without one the walk
 * compares the raw announced strings. Never throws: an unexpandable name
 * maps to itself, so the raw comparison still runs.
 */
using NameExpander = std::function<std::string(const std::string &, bool is_service)>;

/// One announced MCU parameter.
/**
 * The PAR-2 type, the PAR-4 flags, the name, and the default value as
 * its wire bytes (PAR-1, PAR-3).
 */
struct ParamInfo
{
  std::uint8_t index = 0;  ///< The wire index.
  std::uint8_t type = 0;  ///< The PAR-2 type.
  std::uint8_t flags = 0;  ///< The PAR-4 flags.
  std::string name;  ///< The parameter name.
  std::vector<std::uint8_t> default_value;  ///< The default as wire bytes.
  /// Two parameters match when every field matches.
  /**
   * \param[in] other the parameter to compare.
   * \return True when every field matches.
   */
  bool operator==(const ParamInfo & other) const
  {
    return index == other.index && type == other.type && flags == other.flags &&
           name == other.name &&
           default_value == other.default_value;
  }
  /// Two parameters differ when any field differs.
  /**
   * \param[in] other the parameter to compare.
   * \return True when any field differs.
   */
  bool operator!=(const ParamInfo & other) const
  {
    return !(*this == other);
  }
};

/// One service of section 7.8.
/**
 * The walk index, the SVR-2 role the DECLARE named, the first 8 bytes of
 * the type's hash, and the names. Status is the host's verdict on the
 * DECLARE, mirroring the topic verdicts.
 */
struct ServiceInfo
{
  std::uint8_t index = 0;  ///< The walk index.
  std::uint8_t role = 0;  ///< The SVR-2 role the DECLARE named.
  std::array<std::uint8_t, 8> type_hash{};  ///< The first 8 hash bytes.
  std::string type_name;  ///< The announced ROS service type.
  std::string service_name;  ///< The announced service name.
  std::uint8_t status = 0;  ///< The host verdict on the DECLARE.
  /// Two service announcements match when every field matches.
  /**
   * \param[in] other the announcement to compare.
   * \return True when every field matches.
   */
  bool operator==(const ServiceInfo & other) const
  {
    return index == other.index && role == other.role && type_hash == other.type_hash &&
           type_name == other.type_name && service_name == other.service_name &&
           status == other.status;
  }
  /// Two service announcements differ when any field differs.
  /**
   * \param[in] other the announcement to compare.
   * \return True when any field differs.
   */
  bool operator!=(const ServiceInfo & other) const
  {
    return !(*this == other);
  }
};

/// The SVR-2 roles a DECLARE names.
/**
 * The MCU serves the service, or the MCU calls it.
 */
constexpr std::uint8_t kServiceRoleServer = 0u;
/// The MCU calls the service named by the DECLARE.
constexpr std::uint8_t kServiceRoleClient = 1u;

/// The walk STATUS verdicts section 7.8 names, mirroring the topic verdicts.
constexpr std::uint8_t kServiceStatusOk = 0u;
/// The DECLARE named an unknown service type.
constexpr std::uint8_t kServiceStatusUnknownType = 1u;
/// The DECLARE carried a mismatching type hash.
constexpr std::uint8_t kServiceStatusHashMismatch = 2u;
/// The DECLARE named a service already announced.
constexpr std::uint8_t kServiceStatusNameConflict = 3u;

/// Names the section 7.8 verdict for one DECLARE.
/**
 * Like the topic resolver names the section 8.2 verdict. The service
 * names and the announced hash are what the DECLARE carried.
 */
using ServiceResolver = std::function<std::uint8_t(const ServiceInfo &)>;

/// One action of section 7.9.
/**
 * The walk index, the first 8 bytes of the type's hash, and the names.
 * Status is the host's verdict on the DECLARE, mirroring the topic
 * verdicts. Every MCU action is one it serves; the bridge is the ROS 2
 * action server on its behalf.
 */
struct ActionInfo
{
  std::uint8_t index = 0;  ///< The walk index.
  std::array<std::uint8_t, 8> type_hash{};  ///< The first 8 hash bytes.
  std::string type_name;  ///< The announced ROS action type.
  std::string action_name;  ///< The announced action name.
  std::uint8_t status = 0;  ///< The host verdict on the DECLARE.
  /// Two action announcements match when every field matches.
  /**
   * \param[in] other the announcement to compare.
   * \return True when every field matches.
   */
  bool operator==(const ActionInfo & other) const
  {
    return index == other.index && type_hash == other.type_hash &&
           type_name == other.type_name && action_name == other.action_name &&
           status == other.status;
  }
  /// Two action announcements differ when any field differs.
  /**
   * \param[in] other the announcement to compare.
   * \return True when any field differs.
   */
  bool operator!=(const ActionInfo & other) const
  {
    return !(*this == other);
  }
};

/// The walk STATUS verdicts section 7.9 names, mirroring the topic verdicts.
constexpr std::uint8_t kActionStatusOk = 0u;
/// The DECLARE named an unknown action type.
constexpr std::uint8_t kActionStatusUnknownType = 1u;
/// The DECLARE carried a mismatching type hash.
constexpr std::uint8_t kActionStatusHashMismatch = 2u;
/// The DECLARE named an action already announced.
constexpr std::uint8_t kActionStatusNameConflict = 3u;

/// Names the section 7.9 verdict for one DECLARE.
/**
 * Like the service resolver names the section 7.8 verdict. The action
 * names and the announced hash are what the DECLARE carried.
 */
using ActionResolver = std::function<std::uint8_t(const ActionInfo &)>;

/// The session's observable edge.
/**
 * Log lines the bridge forwards to its loggers, one call per completed
 * handshake saying whether the new topic table matches the previous one
 * ([SES-20]), and one call per decoded user payload from a topic whose
 * handshake verdict is ok. The MCU's own log lines ([LOG-1]) arrive on
 * mcu_log with the severity [LOG-2] names, so the bridge can log them
 * under its own child name; all default to ignoring.
 */
struct SessionEvents
{
  std::function<void(SessionLog, const std::string &)> log;  ///< A bridge log line.
  std::function<void(bool identical)> handshake_completed;  ///< A handshake finished [SES-20].
  /// A decoded user payload.
  std::function<void(std::uint8_t, const std::vector<std::uint8_t> &)> user_frame;
  std::function<void(SessionLog, const std::string &)> mcu_log;  ///< An MCU log line [LOG-1].
  /// One PARAM_STATUS the MCU reported while connected.
  /**
   * As index and status code. The bridge answers every reliable frame
   * itself; this reports the verdicts the parameters layer (X5) consumes.
   */
  std::function<void(std::uint8_t, std::uint8_t)> param_status;
  /// One REQUEST the MCU sent while connected.
  /**
   * As service index, wire req_id and packed payload. The bridge answers
   * every reliable frame itself; this reports the calls the services
   * layer consumes.
   */
  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> &)>
  service_request;
  /// One RESPONSE the MCU sent while connected.
  /**
   * As wire req_id, RESPONSE status and packed payload. This reports the
   * answers the services layer consumes.
   */
  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> &)>
  service_response;
  /// One GOAL_RESP the MCU sent while connected.
  /**
   * As wire goal_seq and decision. The bridge answers every reliable
   * frame itself; this reports the verdicts the actions layer consumes.
   */
  std::function<void(std::uint8_t, std::uint8_t)> action_goal_response;
  /// One CANCEL_RESP the MCU sent while connected.
  /**
   * As wire goal_seq and decision, for the actions layer.
   */
  std::function<void(std::uint8_t, std::uint8_t)> action_cancel_response;
  /// One FEEDBACK the MCU sent while connected.
  /**
   * As wire goal_seq, action index and packed payload, for the actions
   * layer. Feedback is best effort and never acked.
   */
  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> &)>
  action_feedback;
  /// One RESULT the MCU sent while connected.
  /**
   * As wire goal_seq, outcome and packed payload, for the actions layer.
   */
  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> &)>
  action_result;
};

/// The section 8.2 state machine.
/**
 * poll() advances timers, drains the link and sends what is due; nothing
 * else moves time or touches the port. One slot per session: it owns a
 * claim from the process-wide table while open, so several sessions share
 * one process. Every entry point runs under one recursive lock, so the
 * router may call it from any executor thread while the event handlers
 * reenter through it on the same thread.
 */
class Session
{
public:
  /// Starts the state machine over a port factory.
  /**
   * The ROS clock stamps the CORRECTIONs; the steady clock measures the
   * round trips and the timers.
   *
   * \param[in] config the link timing.
   * \param[in] clock the steady clock for round trips and timers.
   * \param[in] ros_clock the ROS clock for CORRECTION stamps.
   * \param[in] open the port factory.
   * \param[in] resolve the TOPIC_STATUS verdicts.
   * \param[in] events the observable edge.
   * \param[in] resolve_service the SVC_STATUS verdicts.
   * \param[in] resolve_action the ACT_STATUS verdicts.
   * \param[in] expand the announced name to the ROS name it claims.
   * \throws std::invalid_argument when a period is not positive, or when
   * the time sync period is outside 1 to 5000 ms.
   */
  Session(
    SessionConfig config, const Clock & clock, const Clock & ros_clock, TransportFactory open,
    TopicResolver resolve, SessionEvents events = SessionEvents(),
    ServiceResolver resolve_service = ServiceResolver(),
    ActionResolver resolve_action = ActionResolver(), NameExpander expand = NameExpander());

  /// Destroys the session and closes the link.
  ~Session();

  /// Not copyable.
  Session(const Session &) = delete;

  /// Not assignable.
  Session & operator=(const Session &) = delete;

  /// The current state of the section 8.2 diagram.
  /**
   * \return The state poll() advances.
   */
  SessionState state() const;

  /// Whether a HELLO has been accepted.
  /**
   * The recorded token below is the one READY assigned after a completed
   * handshake, and the MCU's echo otherwise: 0 before any READY and
   * after every reboot ([SES-19]).
   *
   * \return True once a HELLO arrived.
   */
  bool seen_hello() const;

  /// The full text of the latest refused HELLO, empty when none is active.
  /**
   * Set by every refused HELLO, cleared by an accepted HELLO and by a
   * port close, so /diagnostics names the reason while refusals continue.
   *
   * \return The refusal text, or an empty string.
   */
  std::string handshake_refused() const;

  /// The recorded session token, 0 when no HELLO is recorded.
  /**
   * The MCU's announced token until READY assigns one ([SES-19]). A
   * reopen clears the recording, so the previous link's token never
   * leaks into the new boot wait.
   *
   * \return The token, or 0 when no usable HELLO is recorded.
   */
  std::uint32_t token() const;

  /// The MCU node name the HELLO carried, empty before the first HELLO.
  /**
   * \return The announced node name.
   */
  std::string node_name() const;
  /// The last completed handshake's topics, empty before the first one.
  /**
   * \return The announced topics.
   */
  const std::vector<TopicInfo> & topics() const;

  /// The last completed handshake's parameters, in announcement order.
  /**
   * Empty before the first one. Every entry parsed cleanly: the walk
   * keeps no short payload, unknown type, reserved flag, overrun name or
   * misshapen default, so the parameters layer lays the bytes out
   * without rechecking them.
   *
   * \return The announced parameters.
   */
  const std::vector<ParamInfo> & params() const;
  /// The last completed handshake's services, in announcement order.
  /**
   * Empty before the first one. Every entry parsed cleanly: the walk
   * advances past a short payload, an unknown role, or names the length
   * overruns without keeping an entry, so the services layer reads the
   * kept ones without rechecking them. Status is the walk's verdict.
   *
   * \return The announced services.
   */
  const std::vector<ServiceInfo> & services() const;
  /// The last completed handshake's actions, in announcement order.
  /**
   * Empty before the first one. Every entry parsed cleanly: the walk
   * advances past a short payload or names the length overruns without
   * keeping an entry, so the actions layer reads the kept ones without
   * rechecking them. Status is the walk's verdict.
   *
   * \return The announced actions.
   */
  const std::vector<ActionInfo> & actions() const;

  /// The in-progress size of each walk in the handshake in progress.
  /**
   * The completed handshakes report through topics(), params(), services()
   * and actions(); this reports the walks as they collect, so a test or a
   * fuzz oracle can bound a faulty device mid-handshake ([SES-44]).
   */
  struct WalkCollected
  {
    std::size_t topics = 0;  ///< TOPICs collected past the HELLO.
    std::size_t params = 0;  ///< PARAM DECLAREs collected.
    std::size_t services = 0;  ///< SVC DECLAREs collected.
    std::size_t actions = 0;  ///< ACT DECLAREs collected.
  };

  /// How many entries each walk holds in the handshake in progress.
  /**
   * The completed handshake's vectors stay empty until READY commits them,
   * so only this reports a walk a faulty device never ends. Every count is
   * at most the walk's announced count and its configured cap ([SES-44]).
   *
   * \return The in-progress walk sizes.
   */
  WalkCollected walk_collected() const;

  /// How many HELLO refusal reasons the open has seen.
  /**
   * One entry per reason (payload, version, mode, features, tick_hz,
   * max_frame, name), cleared on every open and close, so a storm of
   * distinct invalid HELLOs stays bounded while the reasons still reach
   * /diagnostics through handshake_refused().
   *
   * \return The refusal reason count.
   */
  std::size_t hello_refusal_reasons() const;

  /// The latest MCU heartbeat counters.
  /**
   * \return The counters [HB-2] carries.
   */
  McuCounters mcu_counters() const;

  /// Running sums of the MCU error report counts per code ([ERR-6]).
  /**
   * Each decoded report adds its count to its code's slot, so a wrapped
   * count still adds up. Slot 0 carries code 1 through slot 5 code 6,
   * counting targeted and untargeted reports alike. Zero before the first
   * report; a bridge restart resets every sum.
   *
   * \return The per-code sums.
   */
  std::array<std::uint64_t, 6> error_sums() const;

  /// Lost MCU-to-host frames per user topic ([FRM-15]).
  /**
   * The sum of (seq - expected) mod 256 over every user frame received
   * while connected. The first frame after each handshake expects seq 0,
   * so a first seq of N counts N; gaps accumulate across handshakes.
   *
   * \param[in] topic_id whose gaps to count.
   * \return The lost frame count.
   */
  std::uint32_t seq_gaps(std::uint8_t topic_id) const;

  /// MCU error report counts naming one topic id ([ERR-6]).
  /**
   * In the same slots as error_sums. Zeros when no report named the id,
   * including ids the handshake never announced and the 0xFF no-topic
   * sentinel.
   *
   * \param[in] topic_id whose counts to report.
   * \return The per-code counts.
   */
  std::array<std::uint64_t, 6> error_counts(std::uint8_t topic_id) const;

  /// HELLOs accepted while connected.
  /**
   * The MCU rebooted and announced a new handshake ([SES-19], [SES-21]).
   * Link timeouts re-handshake without a HELLO and do not count.
   *
   * \return How many reboots the session saw.
   */
  std::uint32_t resets() const;

  /// Whether a reset storm holds the re-handshake.
  /**
   * True from the reset past max_resets_per_minute in the last 60 s until
   * the backoff expires ([SES-37]). A HELLO that arrives while held
   * replaces the stored announcement without restarting the walk or
   * extending the hold.
   *
   * \return True while the handshake waits out its backoff.
   */
  bool reset_hold() const;

  /// How long the reset hold still waits, in milliseconds.
  /**
   * Zero when no hold is active. The bridge reports it in /diagnostics
   * next to the hold flag ([SES-37]).
   *
   * \return The remaining hold, or 0.
   */
  std::int64_t reset_hold_remaining_ms() const;

  /// Whether the boot wait ran out with no usable HELLO on this open.
  /**
   * Set when the wait's deadline passes with no recorded HELLO
   * ([SES-13]), and cleared on every open. A handshake that starts at
   * the expiry from a recorded HELLO leaves it false. The flag is per
   * open: a later HELLO on the same open starts a new handshake but
   * keeps the open's history.
   *
   * \return True when the boot wait expired with no HELLO on this open.
   */
  bool boot_wait_expired() const;

  /// When the link last entered connected, in steady-clock nanoseconds.
  /**
   * Zero before the first handshake. The bridge reports it in
   * /diagnostics so the handshake wait judges the transition instead of
   * the report's arrival.
   *
   * \return The entry time, in the steady clock's domain.
   */
  std::int64_t connected_at_ns() const;

  /// Whether the estimator has anchored a correction.
  /**
   * False before the first CORRECTION, after every re-handshake, and
   * while time sync is disabled.
   *
   * \return True when a correction is anchored.
   */
  bool time_available() const;

  /// Whether the MCU's `double` is 32 bits, so float64 travels narrow.
  /**
   * The HELLO features byte carries it ([CTL-2] bit 4). Services and actions
   * pack and unpack against it where topics use their narrow flag.
   *
   * \return True when the handshake announced 32-bit doubles.
   */
  bool narrow_float64() const;

  /// The H8 time sync values.
  /**
   * The fitted ROS time at MCU tick zero, the fitted drift, the latest
   * round trip. Zero while unavailable.
   *
   * \return The fitted offset in nanoseconds.
   */
  std::int64_t time_offset_ns() const;

  /// The fitted drift of the H8 time sync values.
  /**
   * In nanoseconds of ROS time per nominal MCU millisecond.
   *
   * \return The drift.
   */
  std::int16_t time_drift_ppm() const;

  /// The latest round trip of the H8 time sync values.
  /**
   * \return The round trip in nanoseconds.
   */
  std::int64_t time_round_trip_ns() const;

  /// Unsent bytes held for the link, user and control frames together.
  /**
   * \return How many bytes wait.
   */
  std::size_t pending_bytes() const;

  /// Whether unsent bytes fill the MCU cap.
  /**
   * True when EAGAIN-blocked bytes reach the MCU's receive capacity, so
   * send_user would refuse: the router holds its pacer until the link
   * drains instead of arming a timer for bytes no timer can move.
   *
   * \return True when blocked.
   */
  bool send_blocked() const;

  /// The next time timed work is due.
  /**
   * The earliest deadline run_timers() watches: the reconnect, the boot
   * wait, the HELLO_REQ repeat, the walk timeouts, the heartbeat, the link
   * timeout, the reliable retries, the next PING and the correction floor.
   * A blocked link sets no retry, since EAGAIN-blocked bytes ride the next
   * receive, transmit or ceiling pass instead of a timer. Absolute, in the
   * steady clock's domain.
   *
   * \return The earliest due time.
   */
  std::optional<std::chrono::nanoseconds> next_deadline() const;

  /// Control frames a newer frame of the same slot replaced.
  /**
   * While the link could not take bytes, for the H8 diagnostics
   * ([SES-33]).
   *
   * \return How many frames were coalesced.
   */
  std::uint32_t control_coalesced() const;
  /// Queues one host-to-MCU payload on its topic.
  /**
   * Assigns the topic's next seq and flushes the link. The seq restarts at
   * 0 after each handshake. False when the link already holds the MCU's
   * receive capacity in unsent bytes: the frame waits for the link instead
   * of growing the host heap ([SES-32]). True always goes out when nothing
   * is pending.
   *
   * \param[in] topic_id whose seq to assign.
   * \param[in] payload the packed payload to queue.
   * \return True when the frame went out or queued.
   */
  bool send_user(std::uint8_t topic_id, const std::vector<std::uint8_t> & payload);

  /// Queues one PARAM_SET on the reliable channel (REL-2, REL-7).
  /**
   * The value bytes travel after the index, laid out the way section 7.6
   * lays the value out. False unless connected; a queued SET goes out
   * behind the outstanding one, at most one per index, with the next rel
   * seq.
   *
   * \param[in] index which parameter to set.
   * \param[in] value the value as wire bytes.
   * \return True when the SET queued.
   */
  bool send_param_set(std::uint8_t index, const std::vector<std::uint8_t> & value);

  /// PARAM_SET frames the spent retry dropped ([REL-2]), for diagnostics.
  /**
   * \return How many SETs were dropped.
   */
  std::uint32_t reliable_dropped() const;
  /// Queued SETs and REQUESTs a newer frame to the same index replaced.
  /**
   * For diagnostics ([REL-7], [SVR-10]).
   *
   * \return How many were replaced.
   */
  std::uint32_t reliable_replaced() const;
  /// Queues one SVC_REQUEST on the reliable channel (SVR-4, SVR-10).
  /**
   * The req_id and the packed request bytes travel after the index. False
   * unless connected, for an unknown index, a non-server entry, or a
   * payload the MCU's announced limits cannot take; a queued REQUEST goes
   * out behind the outstanding frame, at most one per index, with the
   * next rel seq.
   *
   * \param[in] index which service to call.
   * \param[in] req_id the wire id matching the RESPONSE.
   * \param[in] payload the packed request bytes.
   * \return True when the REQUEST queued.
   */
  bool send_service_request(
    std::uint8_t index, std::uint8_t req_id, const std::vector<std::uint8_t> & payload);
  /// Queues one SVC_RESPONSE answering the MCU's outstanding call (SVR-5).
  /**
   * The status and the packed response bytes travel after the req_id. A
   * nonzero status carries no response payload. False unless connected or
   * the req_id is not the MCU's outstanding call; a queued RESPONSE goes
   * out before queued REQUESTs.
   *
   * \param[in] req_id the MCU call to answer.
   * \param[in] status the outcome, 0 for success.
   * \param[in] payload the packed response bytes.
   * \return True when the RESPONSE queued.
   */
  bool send_service_response(
    std::uint8_t req_id, std::uint8_t status, const std::vector<std::uint8_t> & payload);
  /// Queues one ACT_GOAL on the reliable channel (ACT-3).
  /**
   * The goal_seq, the action index and the packed goal bytes travel after
   * the rel_seq. False unless connected or for an unknown index; a queued
   * GOAL goes out behind the outstanding frame, at most one per index.
   *
   * \param[in] index which action to start.
   * \param[in] goal_seq the wire goal this GOAL carries.
   * \param[in] payload the packed goal bytes.
   * \return True when the GOAL queued.
   */
  bool send_action_goal(
    std::uint8_t index, std::uint8_t goal_seq, const std::vector<std::uint8_t> & payload);
  /// Queues one ACT_CANCEL on the reliable channel (ACT-3).
  /**
   * The goal_seq travels after the rel_seq. False unless connected; a
   * queued CANCEL goes out behind the outstanding frame, replacing any
   * queued CANCEL.
   *
   * \param[in] goal_seq the wire goal this CANCEL carries.
   * \return True when the CANCEL queued.
   */
  bool send_action_cancel(std::uint8_t goal_seq);

  /// The MCU's announced maximum frame, 0 before the first HELLO.
  /**
   * A sender stays within both limits ([FRM-11]).
   *
   * \return The announced max_frame.
   */
  std::uint16_t mcu_max_frame() const;

  /// The MCU's announced receive capacity, 0 before the first HELLO.
  /**
   * A sender stays within both limits ([FRM-11]).
   *
   * \return The announced rx_capacity.
   */
  std::uint16_t mcu_rx_capacity() const;

  /// Advances timers, drains the link and sends what is due.
  /**
   * Nothing else moves time or touches the port.
   */
  void poll();

  /// Drains what arrived and runs no timer.
  /**
   * The readiness wakeup's entry: bytes cost their frames and nothing else,
   * so a byte on a quiet line never pays for a timer pass. One pass moves
   * at most a bounded number of frames, bytes and time, then reports the
   * remainder below, so a flooded link never holds the executor past its
   * other work. A hung-up link is closed here the same way poll() closes it.
   *
   * \return True when the link produced bytes, a frame landed, or the link
   * closed; false when the port had nothing and the caller may sleep again.
   */
  bool receive();

  /// Whether the last receive pass stopped on its bound with work left.
  /**
   * True until the next receive() or poll() runs. The bridge re-arms its
   * wakeup while this holds, so the remainder is picked up without waiting
   * for new bytes; a drained link reports false.
   *
   * \return True when another receive pass is owed.
   */
  bool receive_pending() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace r2s_bridge

#endif  // R2S_BRIDGE__SESSION_HPP_

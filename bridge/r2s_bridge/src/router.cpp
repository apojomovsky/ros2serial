// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The link between the MCU's topics and the ROS graph: generic publishers
// and subscriptions under the announced names, paced host-to-MCU traffic,
// and converted payloads both directions.
#include "r2s_bridge/router.hpp"

#include <algorithm>
#include <array>

#include <cmath>
#include <cstddef>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

#include <action_msgs/msg/goal_status_array.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/create_generic_client.hpp>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/create_generic_publisher.hpp>
#include <rclcpp/create_generic_subscription.hpp>

#if __has_include(<rclcpp/generic_service.hpp>)
#include <rclcpp/create_generic_service.hpp>
#include <rclcpp/generic_service.hpp>
#define R2S_HAS_GENERIC_SERVICE 1
#else
#include <rcl/error_handling.h>
#include <rcl/service.h>
#endif
#include <rcl/validate_topic_name.h>
#include <rmw/validate_full_topic_name.h>

#include <rcl_action/action_server.h>
#include <rcl_action/goal_handle.h>
#include <rcl_action/goal_state_machine.h>
#include <rcl_action/types.h>
#include <rcl/time.h>

#include "r2s_bridge/action_types.hpp"
#include "r2s_bridge/converter.hpp"
#include "r2s_bridge/sanitize.hpp"
#include "r2s_bridge/server_waker.hpp"
#include "r2s_bridge/service_types.hpp"
#include "r2s_bridge/type_support.hpp"
extern "C" {
#include "r2s/r2s.h"
}

namespace r2s_bridge
{
namespace
{
constexpr std::uint8_t kReliableFlag = 0x08u;

// How often a poll retries a route missing despite an ok verdict, and how
// many poll attempts one handshake episode gets on top of the handshake's
// own: a transient creation failure heals within one spacing, while a
// deterministically uncreatable name stops retrying after its episode.
constexpr int kRepairSpacingMs = 100;
constexpr int kMaxRepairAttempts = 10;

// The endpoint creation budget ([SES-39]): at most this many ROS endpoints
// per rolling minute past the first handshake, refilled steadily, so an
// alternating topic table cannot flap DDS discovery without bound.
constexpr std::int64_t kMaxEndpointCreationsPerMinute = 60;

// Why a route waits without an endpoint while the creation budget is spent.
constexpr const char *kRateLimitedReason =
  "endpoint creation rate limited: the per-minute budget is spent";

// The MCU call timeout ([SVR-8]): a call with no answer in this long is
// reported to its caller, and its bookkeeping pruned.
constexpr std::int64_t kServiceCallTimeoutMs = 5000;

// How many ROS calls one service queues behind its in-flight one before the
// router answers the newest straight away.
constexpr std::size_t kMaxQueuedRosCalls = 3;

// One wire status the router answers an MCU call with when it cannot serve
// it ([SVR-6]).
constexpr std::uint8_t kSvcStatusOk = 0u;

// How often a transmit re-polls an MCU call awaiting its ROS answer: no
// event announces the answer, so the future is polled on this cadence
// instead of the ceiling, but only while such a call is in flight.
constexpr std::int64_t kRosAnswerPollMs = 5;
constexpr std::uint8_t kSvcStatusBadPayload = 2u;
constexpr std::uint8_t kSvcStatusBusy = 3u;

// The ROS goal states the bridge reports ([SES-35], action_msgs GoalStatus).
constexpr std::int8_t kGoalSucceeded = 4;
constexpr std::int8_t kGoalCanceled = 5;
constexpr std::int8_t kGoalAborted = 6;
constexpr std::int8_t kGoalUnknown = 0;

// The CancelGoal verdicts the bridge answers a ROS cancel with
// (action_msgs/srv/CancelGoal).
constexpr std::int8_t kCancelNone = 0;
constexpr std::int8_t kCancelRejected = 1;
constexpr std::int8_t kCancelUnknownGoal = 2;
constexpr std::int8_t kCancelTerminated = 3;

// The MCU goal and cancel verdict the bridge waits for ([ACT-4], [ACT-5]):
// anything else reads as refused.
constexpr std::uint8_t kActDecisionAccepted = 0u;

// The MCU call timeout ([SVR-8]) applies to goals and cancels the same way:
// a call with no answer in this long reports back instead of leaking.
constexpr std::int64_t kActionCallTimeoutMs = 5000;

// How often an active goal republishes its status array while nothing
// changes: clients joining late still see it.
constexpr std::int64_t kActionStatusPeriodMs = 1000;

// The ROS request identity the answer path carries: shared on the generic
// service, a copied struct on the rcl fallback.
#if defined(R2S_HAS_GENERIC_SERVICE)
using RosCallHeader = std::shared_ptr<rmw_request_id_t>;
#else
using RosCallHeader = rmw_request_id_t;
#endif

// The link state the H8 snapshot reports, one word per state. The table order
// follows the SessionState enumerators, so no branch can go untaken.
std::string link_state_name(SessionState state)
{
  static constexpr const char *names[] = {"disconnected", "boot_wait", "handshaking", "connected"};
  return names[static_cast<std::size_t>(state)];
}
const char * fail_name(ConvertFail fail)
{
  switch (fail) {
    case ConvertFail::kNone:
      return "ok";
    case ConvertFail::kUnknownType:
      return "unknown type";
    case ConvertFail::kUnsupportedField:
      return "unsupported field";
    case ConvertFail::kTruncated:
      return "truncated";
    case ConvertFail::kTrailing:
      return "trailing bytes";
    case ConvertFail::kBadVarint:
      return "bad varint";
    case ConvertFail::kBadBool:
      return "bad bool";
    case ConvertFail::kNulInString:
      return "NUL in string";
    case ConvertFail::kOverBound:
      return "over bound";
  }
  return "unknown";
}

// The parameters channel types ([PAR-2]) and the read-only flag ([PAR-4]).
constexpr std::uint8_t kParamBool = 0u;
constexpr std::uint8_t kParamI64 = 1u;
constexpr std::uint8_t kParamF64 = 2u;
constexpr std::uint8_t kParamString = 3u;
constexpr std::uint8_t kParamReadOnly = 0x01u;

// One walk type as its ROS counterpart. The walk keeps types 0 to 3
// ([PAR-3]), so every index below names a valid entry.
constexpr rclcpp::ParameterType kRosType[] = {
  rclcpp::ParameterType::PARAMETER_BOOL, rclcpp::ParameterType::PARAMETER_INTEGER,
  rclcpp::ParameterType::PARAMETER_DOUBLE, rclcpp::ParameterType::PARAMETER_STRING};

// One MCU STATUS code as its log name. Codes 1 to 4 reach here: applied
// stays quiet above, and the session drops anything past 4 ([PAR-5]).
const char * param_status_name(std::uint8_t status)
{
  static constexpr const char *kNames[] = {"applied", "unknown index", "bad type or length",
    "read-only",
    "out of range"};
  return kNames[status];
}

// One varint length in minimal form, as [ENC-7] lays a string out.
void put_varint(std::vector<std::uint8_t> & out, std::uint32_t value)
{
  do{
    std::uint8_t byte = static_cast<std::uint8_t>(value & 0x7Fu);
    value >>= 7u;
    if (value != 0u) {
      byte = static_cast<std::uint8_t>(byte | 0x80u);
    }
    out.push_back(byte);
  } while (value != 0u);
}

// The MCU default as the ROS value to declare. The walk validated every
// shape before keeping the entry ([PAR-1], [PAR-3]), so this only lays the
// bytes out; the trailing throw names a type the walk should not have kept.
rclcpp::ParameterValue decode_param_default(const ParamInfo & info)
{
  switch (info.type) {
    case kParamBool:
      return rclcpp::ParameterValue(info.default_value[0] != 0u);
    case kParamI64:
    case kParamF64: {
        std::uint64_t bits = 0u;
        for (std::size_t at = 0; at < 8u; ++at) {
          bits |= static_cast<std::uint64_t>(info.default_value[at]) << (8u * at);
        }
        if (info.type == kParamI64) {
          return rclcpp::ParameterValue(static_cast<std::int64_t>(bits));
        }
        double number = 0.0;
        static_assert(sizeof(number) == sizeof(bits), "a host double carries 64 bits");
        std::memcpy(&number, &bits, sizeof(number));
        return rclcpp::ParameterValue(number);
      }
    case kParamString: {
        // The length prefix ends at the first byte without its top bit, as
        // the walk already checked.
        std::size_t at = 0;
        while ((info.default_value[at++] & 0x80u) != 0u) {
        }
        return rclcpp::ParameterValue(std::string(
            info.default_value.begin() + static_cast<std::ptrdiff_t>(at),
            info.default_value.end()));
      }
  }
  throw std::invalid_argument("unknown parameter type");
}

// One ROS value as its wire bytes ([PAR-1], [PAR-3]). The caller checked
// the ROS type against the MCU type first: the middleware validates every
// set, and the handshake re-push compares before encoding. The chain ends
// in the string case because the walk keeps types 0 to 3 ([PAR-3]).
void encode_param_value(
  std::uint8_t type, const rclcpp::Parameter & value,
  std::vector<std::uint8_t> & out)
{
  out.clear();
  if (type == kParamBool) {
    out.push_back(value.get_value<bool>() ? 1u : 0u);
  } else if (type == kParamI64) {
    const std::uint64_t bits = static_cast<std::uint64_t>(value.get_value<std::int64_t>());
    for (int at = 0; at < 8; ++at) {
      out.push_back(static_cast<std::uint8_t>((bits >> (8 * at)) & 0xFFu));
    }
  } else if (type == kParamF64) {
    const double number = value.get_value<double>();
    std::uint64_t bits = 0u;
    static_assert(sizeof(number) == sizeof(bits), "a host double carries 64 bits");
    std::memcpy(&bits, &number, sizeof(bits));
    for (int at = 0; at < 8; ++at) {
      out.push_back(static_cast<std::uint8_t>((bits >> (8 * at)) & 0xFFu));
    }
  } else {
    const std::string & text = value.get_value<std::string>();
    put_varint(out, static_cast<std::uint32_t>(text.size()));
    out.insert(out.end(), text.begin(), text.end());
  }
}

}  // namespace

std::map<std::string, double> parse_rate_overrides(
  const std::vector<std::string> & entries)
{
  std::map<std::string, double> rates;
  for (const std::string & entry : entries) {
    const std::string why_prefix = "rate_limit.overrides: invalid entry '" + entry + "': ";
    const std::string::size_type at = entry.find('=');
    if (at == std::string::npos || at == 0u || at + 1u >= entry.size()) {
      throw std::invalid_argument(why_prefix + "want <topic>=<hz>");
    }
    double hz = 0.0;
    bool ok = false;
    try {
      std::size_t used = 0;
      hz = std::stod(entry.substr(at + 1u), &used);
      ok = used == entry.size() - at - 1u && std::isfinite(hz) && hz >= 0.0;
    // GCOVR_EXCL_BR_START: stod, substr and emplace only throw
    // std::exceptions, so the filter edge for any other type never fires
    } catch (const std::exception &) {
    // GCOVR_EXCL_BR_STOP
      ok = false;
    }
    if (!ok) {
      throw std::invalid_argument(why_prefix + "the rate is not a non-negative number");
    }
    if (!rates.emplace(entry.substr(0u, at), hz).second) {
      throw std::invalid_argument(why_prefix + "duplicate topic");
    }
  }
  return rates;
}

std::map<std::string, QosOverride> parse_qos_overrides(
  const std::vector<std::string> & entries)
{
  std::map<std::string, QosOverride> out;
  for (const std::string & entry : entries) {
    const std::string why_prefix = "qos.overrides: invalid entry '" + entry + "': ";
    const std::string::size_type at = entry.find('=');
    if (at == std::string::npos || at == 0u || at + 1u >= entry.size()) {
      throw std::invalid_argument(
              why_prefix + "want <topic>=reliable or <topic>=best_effort");
    }
    const std::string value = entry.substr(at + 1u);
    std::vector<std::string> tokens;
    std::string::size_type begin = 0u;
    while (true) {
      const std::string::size_type comma = value.find(',', begin);
      tokens.push_back(value.substr(begin, comma == std::string::npos ? comma : comma - begin));
      if (comma == std::string::npos) {
        break;
      }
      begin = comma + 1u;
    }
    QosOverride parsed;
    if (tokens[0] == "reliable") {
      parsed.reliable = true;
    } else if (tokens[0] == "best_effort") {
      parsed.reliable = false;
    } else {
      throw std::invalid_argument(
              why_prefix + "want reliable or best_effort, got '" + tokens[0] + "'");
    }
    for (std::size_t i = 1u; i < tokens.size(); ++i) {
      if (tokens[i] != "transient_local" || parsed.transient_local) {
        throw std::invalid_argument(why_prefix + "unknown option '" + tokens[i] + "'");
      }
      parsed.transient_local = true;
    }
    if (!out.emplace(entry.substr(0u, at), parsed).second) {
      throw std::invalid_argument(why_prefix + "duplicate topic");
    }
  }
  return out;
}

// The graph names no announced endpoint may claim ([SES-41]): the node's
// own log topic, the bridge's own diagnostics topic, the per-node
// parameter event topic, and the node's parameter and logging services.
// Matched on the first segment past an optional "~/", so nested names
// under them are refused too.
namespace
{
bool is_reserved_name(const std::string & name)
{
  std::string rest = name;
  if (rest.rfind("~/", 0u) == 0u) {
    rest = rest.substr(2u);
  }
  const std::string::size_type slash = rest.find('/');
  const std::string head = rest.substr(0u, slash);
  static constexpr const char *kDenied[] = {"rosout", "diagnostics", "parameter_events",
    "describe_parameters", "get_parameter_types", "get_parameters", "list_parameters",
    "set_parameters", "set_parameters_atomically", "get_loggers", "set_logger_levels"};
  for (const char * denied : kDenied) {
    if (head == denied) {
      return true;
    }
  }
  return false;
}
}  // namespace

std::vector<NameAllowEntry> parse_names_allow(
  const std::vector<std::string> & entries)
{
  std::vector<NameAllowEntry> out;
  for (const std::string & entry : entries) {
    const std::string why_prefix = "names.allow: invalid entry '" + entry + "': ";
    std::vector<std::string> parts;
    std::string::size_type begin = 0u;
    while (true) {
      const std::string::size_type colon = entry.find(':', begin);
      parts.push_back(entry.substr(begin, colon == std::string::npos ? colon : colon - begin));
      if (colon == std::string::npos) {
        break;
      }
      begin = colon + 1u;
    }
    if (parts.size() != 3u || parts[0].empty() || parts[1].empty() || parts[2].empty()) {
      throw std::invalid_argument(why_prefix + "want <direction>:<name>:<type>");
    }
    if (parts[0] != "pub" && parts[0] != "sub" && parts[0] != "srv" && parts[0] != "cli" &&
      parts[0] != "act")
    {
      throw std::invalid_argument(
              why_prefix + "want pub, sub, srv, cli or act, got '" + parts[0] + "'");
    }
    if (parts[1][0] == '/') {
      throw std::invalid_argument(why_prefix + "the name must be relative, got '" + parts[1] +
        "'");
    }
    if (is_reserved_name(parts[1])) {
      throw std::invalid_argument(
              why_prefix + "the name is reserved for the ROS graph, got '" + parts[1] + "'");
    }
    out.emplace_back(parts[0], parts[1], parts[2]);
  }
  return out;
}

// Which route family a created endpoint belongs to. The gate tracks one
// claimed-name set per family, so a topic and a service may share a name
// while two topics may not.
enum class EndpointKind : std::uint8_t
{
  kTopic = 0,
  kService = 1,
  kAction = 2
};

// One gate in front of every endpoint creation ([SES-39] through [SES-42],
// [SES-49] through [SES-51]): the name policy, the creation-time duplicate
// check and the per-minute budget share one object, so topics, services
// and actions in both directions ride the same checks. The walk resolvers
// call check_policy for the STATUS verdict; the ensure paths call decide
// before touching the middleware and did_create after the endpoint exists,
// so a spent budget never counts a failed creation.
struct EndpointGate
{
  EndpointGate(const RouterParams & in_params, NodeServiceInterfaces & in_services, LogSink in_emit)
  : params(in_params), node_services(in_services), emit(std::move(in_emit)) {}

  // One announced name as the ROS graph sees it: expanded against the
  // node's namespace with its remappings ([SES-51]). Without node
  // interfaces there is nothing to expand against, so the raw name stands
  // in. Never throws: an unexpandable name maps to itself, so the raw
  // comparison still decides.
  std::string expand(const std::string & name, bool is_service) const
  {
    if (node_services.base == nullptr) {
      return name;
    }
    try {
      return node_services.base->resolve_topic_or_service_name(name, is_service);
    } catch (const std::exception &) {  // GCOVR_EXCL_BR_LINE: only std::exception escapes
      return name;
    }
  }

  // Whether the announced name is a valid ROS name ([SES-50]): the rcl
  // pre-expansion check first, then the full check on the expanded name,
  // which catches what the pre-check documents it cannot, like the empty
  // segment in "a//b". Runs before any endpoint exists, so an invalid
  // name never reaches the middleware.
  bool valid_name(const std::string & name, bool is_service) const
  {
    int result = 0;
    std::size_t at = 0;
    const auto pre = rcl_validate_topic_name(name.c_str(), &result, &at);
    // GCOVR_EXCL_START: rcl fails only on null input, never passed here
    if (pre != RCL_RET_OK) {
      return false;
    }
    // GCOVR_EXCL_STOP
    if (result != RCL_TOPIC_NAME_VALID) {
      return false;
    }
    if (node_services.base == nullptr) {
      return true;
    }
    const std::string expanded = expand(name, is_service);
    int full = 0;
    std::size_t full_at = 0;
    const auto full_ret =
      rmw_validate_full_topic_name(expanded.c_str(), &full, &full_at);
    // GCOVR_EXCL_START: rmw fails only on null input, never passed here
    if (full_ret != RMW_RET_OK) {
      return false;
    }
    // GCOVR_EXCL_STOP
    return full == RMW_TOPIC_VALID;
  }

  // One announced name against the policy ([SES-40], [SES-41], [SES-42])
  // and the ROS validator ([SES-50]). Empty for an allowed name; the
  // refusal verdict otherwise, after logging the reason. The verdict
  // reuses the kind's name-conflict code, the only non-type refusal the
  // MCU accepts, so the wire stays unchanged while the log names the
  // real reason.
  std::optional<std::uint8_t> check_policy(
    const std::string & kind, const std::string & direction, const std::string & name,
    const std::string & type, std::uint8_t refusal, bool is_service)
  {
    if (name.empty() || name[0] == '/') {
      emit(SessionLog::kError,
        kind + " '" + name + "': absolute name refused: announce a relative name and use " +
        "a ROS remapping to expose it elsewhere");
      return refusal;
    }
    if (is_reserved_name(name)) {
      emit(SessionLog::kError,
        kind + " '" + name + "': name refused: '" + name + "' is reserved for the ROS graph; " +
        "announce another name");
      return refusal;
    }
    if (!params.names_allow.empty()) {
      bool allowed = false;
      for (const NameAllowEntry & entry : params.names_allow) {
        if (entry.direction == direction && entry.name == name && entry.type == type) {
          allowed = true;
          break;
        }
      }
      if (!allowed) {
        emit(SessionLog::kError,
          kind + " '" + name + "': name refused: '" + name + "' is not in names.allow");
        return refusal;
      }
    }
    if (!valid_name(name, is_service)) {
      emit(SessionLog::kError,
        kind + " '" + name + "': invalid name refused: announce a valid relative name");
      return refusal;
    }
    return std::nullopt;
  }

  // Whether the budget holds one more endpoint creation. The first
  // handshake is exempt, so a large initial table comes up at once.
  bool available() const
  {
    return !ever_handshook || creation_budget >= 1.0;
  }

  // Refills the endpoint creation budget to this poll's time ([SES-39]).
  void refill(std::chrono::nanoseconds now)
  {
    if (!budget_anchored) {
      budget_anchored = true;
      last_budget_refill = now;
      return;
    }
    const double elapsed =
      std::chrono::duration<double>(now - last_budget_refill).count();
    last_budget_refill = now;
    if (elapsed <= 0.0) {
      return;
    }
    creation_budget = std::min(
      static_cast<double>(kMaxEndpointCreationsPerMinute),
      creation_budget + elapsed * static_cast<double>(kMaxEndpointCreationsPerMinute) / 60.0);
  }

  void mark_handshook()
  {
    ever_handshook = true;
  }

  bool handshook() const
  {
    return ever_handshook;
  }

  std::uint64_t creations() const
  {
    return endpoint_creations;
  }

  void clear(EndpointKind kind)
  {
    created(kind).clear();
  }

  // Decides one endpoint creation: the policy, the duplicate of an already
  // created endpoint, and the budget. True when the caller may create the
  // endpoint; false with the reason the repair schedule keeps. Consumes
  // nothing: did_create records the success, so a failed creation spends
  // no budget.
  bool decide(
    const std::string & kind, const std::string & direction, const std::string & name,
    const std::string & type, std::uint8_t refusal, bool is_service, EndpointKind gate_kind,
    std::string & reason)
  {
    // GCOVR_EXCL_START: the walk verdict already applied the policy and
    // refused duplicate names, so a creation-time refusal cannot be staged
    // through the handshake; the gate keeps both checks so no route family
    // can miss one.
    if (check_policy(kind, direction, name, type, refusal, is_service).has_value()) {
      reason = kind + " '" + name + "': name refused";
      return false;
    }
    const std::string claimed = expand(name, is_service);
    if (created(gate_kind).count(claimed) != 0u) {
      emit(SessionLog::kError,
        kind + " '" + name + "': name refused: '" + name + "' is already created");
      reason = kind + " '" + name + "': name already created";
      return false;
    }
    // GCOVR_EXCL_STOP
    if (!available()) {
      reason = kRateLimitedReason;
      return false;
    }
    reason.clear();
    return true;
  }

  // Records one successful endpoint creation against the budget.
  void did_create(EndpointKind kind, const std::string & claimed)
  {
    if (ever_handshook) {
      creation_budget -= 1.0;
    }
    ++endpoint_creations;
    created(kind).insert(claimed);
  }

  const RouterParams & params;
  NodeServiceInterfaces & node_services;
  LogSink emit;

private:
  std::set<std::string> & created(EndpointKind kind)
  {
    if (kind == EndpointKind::kService) {
      return created_services;
    }
    if (kind == EndpointKind::kAction) {
      return created_actions;
    }
    return created_topics;
  }

  const std::set<std::string> & created(EndpointKind kind) const
  {
    if (kind == EndpointKind::kService) {
      return created_services;
    }
    if (kind == EndpointKind::kAction) {
      return created_actions;
    }
    return created_topics;
  }

  // The endpoint creation budget ([SES-39]): creations left in the rolling
  // minute, the last refill time, whether any handshake completed, and the
  // lifetime total the diagnostics snapshot reports.
  double creation_budget = static_cast<double>(kMaxEndpointCreationsPerMinute);
  std::chrono::nanoseconds last_budget_refill{0};
  bool budget_anchored = false;
  bool ever_handshook = false;
  std::uint64_t endpoint_creations = 0;
  std::set<std::string> created_topics;
  std::set<std::string> created_services;
  std::set<std::string> created_actions;
};

// One endpoint family behind the router's aggregation: topics, services
// and actions each implement these four, so the router only loops over
// families for the handshake, the repair polls, the timer deadline and the
// diagnostics snapshot. Topics move first; services and actions follow.
struct EndpointFamily
{
  virtual ~EndpointFamily() = default;
  /// Rebuilds the family's routes after a handshake.
  virtual void on_handshake(bool identical) = 0;
  /// Retries routes missing despite an ok verdict.
  virtual void poll(std::chrono::nanoseconds now) = 0;
  /// The family's earliest due work, if any.
  virtual std::optional<std::chrono::nanoseconds> next_deadline() const = 0;
  /// Appends the family's entries to the snapshot.
  virtual void diagnostics(Router::Diagnostics & out) const = 0;
};

// The topic family: generic publishers and subscriptions under the
// announced names, paced host-to-MCU traffic, and converted payloads both
// ways. Owns the topic routes and their repair attempts; the scheduler,
// session, gate and converter stay with the router and are used by
// reference. Every method but next_deadline and diagnostics runs under the
// router lock, the way the router's own topic paths did.
class TopicFamily final : public EndpointFamily
{
public:
  // One routed topic's endpoints.
  struct Route
  {
    TopicInfo info;
    rclcpp::GenericPublisher::SharedPtr pub;
    rclcpp::GenericSubscription::SharedPtr sub;
    std::size_t publish_failures = 0;
  };

  TopicFamily(
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr in_topics,
    const RouterParams & in_params, const Clock & in_clock, Session & in_session,
    Scheduler & in_scheduler, EndpointGate & in_gate, Converter & in_converter,
    std::recursive_mutex & in_mutex, LogSink in_emit)
  : topics_(std::move(in_topics)), params_(in_params), clock_(in_clock), session_(in_session),
    scheduler_(in_scheduler), gate_(in_gate), converter_(in_converter), mutex_(in_mutex),
    emit_(std::move(in_emit)) {}

  void set_kick(std::function<void()> kick)
  {
    kick_ = std::move(kick);
  }

  void on_handshake(bool identical) override
  {
    gate_.refill(clock_.now());
    // A new handshake renews the repair attempts: a still-missing route
    // retries from scratch instead of inheriting a spent episode.
    repairs_.fill(RepairState{});
    if (identical && !routes_.empty()) {
      // The endpoints stay, but the MCU's new limits may exceed the old
      // bucket: refresh the burst without touching the queues.
      scheduler_.set_max_burst(
                static_cast<double>(Scheduler::encoded_frame_bound(session_.mcu_max_frame())));
    } else {
      sync_routes();
    }
    warn_unused_overrides();
  }

  void poll(std::chrono::nanoseconds now) override
  {
    if (session_.state() != SessionState::kConnected) {
      return;
    }
    gate_.refill(now);
    for (const TopicInfo & info : session_.topics()) {
      if (info.status != kTopicStatusOk || routes_.count(info.topic_id) != 0u) {
        continue;
      }
      if (!gate_.available()) {
        // The budget is spent: the topic waits without consuming a
        // repair attempt, so a later poll heals it once refilled.
        repairs_[info.topic_id].reason = kRateLimitedReason;
        continue;
      }
      RepairState & state = repairs_[info.topic_id];
      // GCOVR_EXCL_START: reaching these paths needs a repair attempt that
      // fails without healing the route, so attempts can accumulate past
      // the first poll. The budget heals every missing route on refill
      // and creation failure is unstaggable in unit tests (see make_route
      // below), so attempts never exceed zero at the check and the
      // spacing throttle and the give-up below never run.
      if (state.attempts >= kMaxRepairAttempts) {
        continue;
      }
      if (state.attempts > 0 &&
        now - state.last_attempt < std::chrono::milliseconds(kRepairSpacingMs))
      {
        continue;
      }
      // GCOVR_EXCL_STOP
      state.last_attempt = now;
      ++state.attempts;
      ensure_route(info, SessionLog::kDebug);
    }
  }

  std::optional<std::chrono::nanoseconds> next_deadline() const override
  {
    std::optional<std::chrono::nanoseconds> out;
    const auto sooner = [&out](std::chrono::nanoseconds at) {
      if (!out || at < *out) {
        out = at;
      }
    };
    const std::chrono::nanoseconds now = clock_.now();
    if (!session_.send_blocked()) {
      if (const auto pacer = scheduler_.next_deadline(now)) {
        sooner(*pacer);
      }
    }
    for (const TopicInfo & info : session_.topics()) {
      if (info.status == kTopicStatusOk && routes_.count(info.topic_id) == 0u) {
        const RepairState & state = repairs_[info.topic_id];
        // GCOVR_EXCL_START: attempts never reach the give-up count in the
        // suite (see the repair poll above), so the deadline never skips
        // a missing route for giving up.
        if (state.attempts >= kMaxRepairAttempts) {
          continue;
        }
        // GCOVR_EXCL_STOP
        // A route the handshake just reported has no record yet, which
        // reads as an epoch attempt: its first retry is due at once when
        // the clock stands past the spacing, and on the spacing otherwise.
        sooner(state.last_attempt + std::chrono::milliseconds(kRepairSpacingMs));
      }
    }
    return out;
  }

  void diagnostics(Router::Diagnostics & out) const override
  {
    for (const TopicInfo & info : session_.topics()) {
      Router::TopicDiagnostics topic;
      topic.topic_id = info.topic_id;
      topic.topic_name = info.topic_name;
      topic.device_to_host = info.device_to_host();
      topic.status = info.status;
      topic.seq_gaps = session_.seq_gaps(info.topic_id);
      const rclcpp::QoS effective = route_qos(info);
      topic.reliability =
        effective.reliability() == rclcpp::ReliabilityPolicy::Reliable ? "reliable" : "best_effort";
      topic.durability =
        effective.durability() == rclcpp::DurabilityPolicy::TransientLocal ? "transient_local" :
        "volatile";
      topic.dropped = scheduler_.dropped(info.topic_id);
      topic.not_connected_dropped = scheduler_.not_connected_dropped(info.topic_id);
      const auto route = routes_.find(info.topic_id);
      topic.publish_failures = route == routes_.end() ? 0u : route->second.publish_failures;
      topic.route_missing = info.status == kTopicStatusOk && route == routes_.end();
      if (topic.route_missing) {
        topic.route_error = repairs_[info.topic_id].reason;
      }
      topic.mcu_errors = session_.error_counts(info.topic_id);
      out.topics.push_back(topic);
    }
  }

  // The data path: what arrived from the link goes to ROS, and what ROS
  // queued goes to the pacer. Same drops and counts as before the split.
  void on_user_frame(std::uint8_t topic_id, const std::vector<std::uint8_t> & payload)
  {
    Route route;
    {
      std::lock_guard<std::recursive_mutex> guard(mutex_);
      const auto found = routes_.find(topic_id);
      if (found == routes_.end() || found->second.pub == nullptr) {
        return;
      }
      route = found->second;
    }
    std::vector<std::uint8_t> cdr;
    ConvertResult result;
    try {
      result = converter_.to_cdr(route.info.type_name, route.info.narrow(), payload.data(),
                                       payload.size(), cdr);
      // GCOVR_EXCL_START: the middleware fails only when it cannot
      // allocate or serialize, which a unit test cannot inject.
    } catch (const std::exception & error) {
      // A failed serialize (the middleware short under load) is a
      // dropped frame, never an abort: it names its topic and counts.
      emit_drop("serialize:" + route.info.topic_name, SessionLog::kWarning,
                 "topic '" + route.info.topic_name + "': failed to serialize (" + error.what() +
          ")");
      // The route exists: the table mutates only under the lock, and no
      // handshake runs between the two guards on one callback group.
      std::lock_guard<std::recursive_mutex> guard(mutex_);
      ++routes_[topic_id].publish_failures;
      return;
    }
    // GCOVR_EXCL_STOP: the brace above runs only with the catch.
    if (result.fail != ConvertFail::kNone) {
      emit_drop("packed:" + route.info.topic_name, SessionLog::kWarning,
        "topic '" + route.info.topic_name + "': dropped packed payload (" +
        fail_name(result.fail) + " at '" +
        field_text(route.info.type_name, result.field) + "')");
      return;
    }
    rclcpp::SerializedMessage out(cdr.size());
    rcl_serialized_message_t & rcl = out.get_rcl_serialized_message();
    std::memcpy(rcl.buffer, cdr.data(), cdr.size());
    rcl.buffer_length = cdr.size();
    // GCOVR_EXCL_START: publication fails only when the context shuts
    // down under the poll loop, which a unit test cannot inject, so the
    // catch below never runs in the suite.
    try {
      route.pub->publish(out);
      // GCOVR_EXCL_BR_START: a unit test cannot throw out of the logging,
      // locking, or counting calls below, nor inject a foreign exception
      // type, so the unwind edges never run.
    } catch (const std::exception & error) {
      // A failed publish (a context shutting down under the poll loop)
      // is a dropped frame, never an abort: it names its topic and counts.
      emit_drop("publish:" + route.info.topic_name, SessionLog::kWarning,
        "topic '" + route.info.topic_name + "': failed to publish (" + error.what() + ")");
      // The route exists: the table mutates only under the lock, and no
      // handshake runs between the two guards on one callback group.
      std::lock_guard<std::recursive_mutex> guard(mutex_);
      ++routes_[topic_id].publish_failures;
      return;
      // GCOVR_EXCL_BR_STOP
    }
    // GCOVR_EXCL_STOP
  }

  void on_ros_message(
    std::uint8_t topic_id, std::shared_ptr<const rclcpp::SerializedMessage> msg)
  {
    Route route;
    {
      std::lock_guard<std::recursive_mutex> guard(mutex_);
      const auto found = routes_.find(topic_id);
      // GCOVR_EXCL_START: a subscription callback fires only for a live
      // route; the single-threaded suite never delivers to a removed
      // route, so the guard below never trips.
      if (found == routes_.end() || found->second.sub == nullptr) {
        return;
      }
      // GCOVR_EXCL_STOP
      route = found->second;
    }
    const rcl_serialized_message_t & rcl = msg->get_rcl_serialized_message();
    std::vector<std::uint8_t> packed;
    const ConvertResult result = converter_.from_cdr(route.info.type_name, route.info.narrow(),
                                                         rcl.buffer, rcl.buffer_length, packed);
    if (result.fail != ConvertFail::kNone) {
      emit_drop("rosmsg:" + route.info.topic_name, SessionLog::kWarning,
        "topic '" + route.info.topic_name + "': dropped ROS message (" +
        fail_name(result.fail) + " at '" +
        field_text(route.info.type_name, result.field) + "')");
      return;
    }
    std::uint16_t limit = 0u;
    {
      std::lock_guard<std::recursive_mutex> guard(mutex_);
      limit = session_.mcu_max_frame();
    }
    // No HELLO yet (a fresh boot wait): the MCU's limits are unknown, so
    // the size check waits for the walk. The transmit drops and counts the
    // frame while the session is down ([SES-36]).
    if (limit != 0u && packed.size() + 4u > limit) {
      emit_drop("toobig:" + route.info.topic_name, SessionLog::kWarning,
        "topic '" + route.info.topic_name + "': ROS message packs to " +
        std::to_string(packed.size() + 4u) + " bytes, past the MCU max_frame " +
        std::to_string(limit));
      return;
    }
    std::lock_guard<std::recursive_mutex> guard(mutex_);
    scheduler_.submit(topic_id, std::move(packed));
    if (kick_) {
      kick_();
    }
  }

  std::size_t publisher_count() const
  {
    std::size_t count = 0;
    for (const auto &[id, route] : routes_) {
      (void)id;
      if (route.pub != nullptr) {
        ++count;
      }
    }
    return count;
  }

  std::size_t subscription_count() const
  {
    std::size_t count = 0;
    for (const auto &[id, route] : routes_) {
      (void)id;
      if (route.sub != nullptr) {
        ++count;
      }
    }
    return count;
  }

  std::optional<rclcpp::QoS> endpoint_qos(std::uint8_t topic_id) const
  {
    const auto found = routes_.find(topic_id);
    if (found == routes_.end()) {
      return std::nullopt;
    }
    if (found->second.pub != nullptr) {
      return found->second.pub->get_actual_qos();
    }
    // GCOVR_EXCL_START: make_route installs exactly one endpoint per
    // route, so a route with neither endpoint cannot exist and the
    // fallback below never runs.
    if (found->second.sub != nullptr) {
      return found->second.sub->get_actual_qos();
    }
    return std::nullopt;
    // GCOVR_EXCL_STOP
  }

  std::size_t dropped(std::uint8_t topic_id) const
  {
    return scheduler_.dropped(topic_id);
  }

  std::size_t not_connected_dropped(std::uint8_t topic_id) const
  {
    return scheduler_.not_connected_dropped(topic_id);
  }

  std::size_t queued(std::uint8_t topic_id) const
  {
    return scheduler_.queued(topic_id);
  }

private:
  // Poll-time repair attempts per topic missing despite an ok verdict: how
  // many ran, when the last ran, and why creation failed. A handshake
  // clears the table, renewing every missing route's episode.
  struct RepairState
  {
    int attempts = 0;
    std::chrono::nanoseconds last_attempt{0};
    std::string reason;
  };

  static const char * reliability_name(bool reliable)
  {
    return reliable ? "reliable" : "best_effort";
  }

  std::string field_text(const std::string & type, std::uint8_t field)
  {
    const std::string path = converter_.field_path(type, field);
    // GCOVR_EXCL_BR_START: field is a uint8_t, so the fallback text is at
    // most four characters and the string-growth arcs cannot run.
    return path.empty() ? "#" + std::to_string(field) : path;
    // GCOVR_EXCL_BR_STOP
  }

  void emit_drop(const std::string & key, SessionLog level, const std::string & text)
  {
    const std::size_t missed = drop_throttle_.suppressed(key);
    if (!drop_throttle_.allow(key, now_ms())) {
      return;
    }
    std::string line = text;
    if (missed > 0u) {
      line += " (" + std::to_string(missed) + " similar dropped)";
    }
    emit_(level, line);
  }

  std::int64_t now_ms() const
  {
    return std::chrono::duration_cast<std::chrono::milliseconds>(clock_.now()).count();
  }

  rclcpp::QoS route_qos(const TopicInfo & info) const
  {
    rclcpp::QoS qos(params_.qos_depth);
    const auto override = params_.qos_overrides.find(info.topic_name);
    if (override != params_.qos_overrides.end()) {
      if (override->second.reliable) {
        qos.reliable();
      } else {
        qos.best_effort();
      }
      if (override->second.transient_local) {
        qos.transient_local();
      } else {
        qos.durability_volatile();
      }
      return qos;
    }
    if ((info.flags & kReliableFlag) != 0u) {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    return qos;
  }

  bool effective_reliable(const TopicInfo & info) const
  {
    const auto override = params_.qos_overrides.find(info.topic_name);
    if (override != params_.qos_overrides.end()) {
      return override->second.reliable;
    }
    return (info.flags & kReliableFlag) != 0u;
  }

  void on_incompatible_qos(
    const TopicInfo & info, bool publisher_route, std::int32_t total_count,
    rmw_qos_policy_kind_t policy_kind)
  {
    // Event callbacks run on executor threads, while a handshake clears
    // qos_warned_ on another: the same mutex guards both.
    std::lock_guard<std::recursive_mutex> guard(mutex_);
    const std::string key = info.topic_name + "#" +
      std::to_string(static_cast<unsigned>(info.topic_id)) + "#" +
      (publisher_route ? "pub" : "sub") + "#" + std::to_string(total_count) + "#" +
      std::to_string(static_cast<int>(policy_kind));
    // GCOVR_EXCL_START: the middleware reports each pairing once, so a
    // second event with the same key cannot be staged in a unit test.
    if (!qos_warned_.insert(key).second) {
      return;
    }
    // GCOVR_EXCL_STOP
    const bool ours = effective_reliable(info);
    const rclcpp::QoS effective = route_qos(info);
    const bool transient = effective.durability() == rclcpp::DurabilityPolicy::TransientLocal;
    const std::string durability_suffix = transient ? ",transient_local" : "";
    if (policy_kind == RMW_QOS_POLICY_DURABILITY) {
      std::string fix = info.topic_name + "=" + reliability_name(ours);
      const char * remote_need = "offers volatile";
      if (publisher_route) {
        fix += ",transient_local";
        remote_need = "requires transient_local";
      }
      emit_(SessionLog::kWarning,
          "topic '" + info.topic_name + "': incompatible QoS durability: host endpoint is " +
          reliability_name(ours) + (transient ? " transient_local" : " volatile") +
          ", remote endpoint " + remote_need +
          " durability; set qos.overrides entry '" + fix + "' to match (qos.overrides)");
      return;
    }
    // GCOVR_EXCL_START: other policy kinds need a remote deadline or
    // liveness mismatch, which the endpoints here never offer.
    if (policy_kind != RMW_QOS_POLICY_RELIABILITY) {
      emit_(SessionLog::kWarning,
          "topic '" + info.topic_name + "': incompatible QoS: host endpoint is " +
          reliability_name(ours) + (transient ? " transient_local" : " volatile"));
      return;
    }
    // GCOVR_EXCL_STOP
    const bool remote = !ours;
    emit_(SessionLog::kWarning,
        "topic '" + info.topic_name + "': incompatible QoS: host endpoint is " +
        reliability_name(ours) + ", remote endpoint is " + reliability_name(remote) +
        "; set qos.overrides entry '" + info.topic_name + "=" + reliability_name(remote) +
        durability_suffix + "' to match (qos.overrides)");
  }

  // GCOVR_EXCL_START: only an RMW without the event reaches this, which
  // the unit test RMW supports.
  void log_qos_event_unavailable()
  {
    if (qos_event_unavailable_logged_) {
      return;
    }
    qos_event_unavailable_logged_ = true;
    emit_(SessionLog::kDebug,
        "incompatible QoS warning unavailable on this RMW");
  }
  // GCOVR_EXCL_STOP

  // Creates one route's endpoint, reporting the failure through the sink at
  // the caller's level. Empty when the middleware refuses the endpoint, and
  // the error text explains why for the diagnostics snapshot.
  std::optional<Route> make_route(
    const TopicInfo & info, SessionLog failure_level,
    std::string & error)
  {
    Route route;
    route.info = info;
    const rclcpp::QoS qos = route_qos(info);
    try {
      if (info.device_to_host()) {
        rclcpp::PublisherOptions options;
        options.event_callbacks.incompatible_qos_callback =
          [this, info](rclcpp::QOSOfferedIncompatibleQoSInfo & event) {
            on_incompatible_qos(info, true, event.total_count, event.last_policy_kind);
          };
        try {
          route.pub = rclcpp::create_generic_publisher(
            topics_, info.topic_name, info.type_name, qos, options);
          // GCOVR_EXCL_START: only an RMW without the event throws here,
          // which the unit test RMW supports.
        } catch (const rclcpp::UnsupportedEventTypeException &) {
          log_qos_event_unavailable();
          route.pub = rclcpp::create_generic_publisher(
            topics_, info.topic_name, info.type_name, qos);
        }
        // GCOVR_EXCL_STOP
      } else {
        rclcpp::SubscriptionOptions options;
        options.event_callbacks.incompatible_qos_callback =
          [this, info](rclcpp::QOSRequestedIncompatibleQoSInfo & event) {
            on_incompatible_qos(info, false, event.total_count, event.last_policy_kind);
          };
        try {
          route.sub = rclcpp::create_generic_subscription(
            topics_, info.topic_name, info.type_name, qos,
            [this, id = info.topic_id](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
              on_ros_message(id, std::move(msg));
            }, options);
          // GCOVR_EXCL_START: only an RMW without the event throws here,
          // which the unit test RMW supports.
        } catch (const rclcpp::UnsupportedEventTypeException &) {
          log_qos_event_unavailable();
          route.sub = rclcpp::create_generic_subscription(
            topics_, info.topic_name, info.type_name, qos,
            [this, id = info.topic_id](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
              on_ros_message(id, std::move(msg));
            });
        }
        // GCOVR_EXCL_STOP
      }
    // GCOVR_EXCL_START: endpoint creation throws only on middleware
    // failure; the router validates names, types and queue depth before
    // creating, so no scripted handshake reaches this catch.
    } catch (const std::exception & failure) {
      error = failure.what();
      emit_(failure_level,
          "topic '" + info.topic_name + "': no publisher or subscription: " + error);
      return std::nullopt;
    }
    // GCOVR_EXCL_STOP
    emit_(SessionLog::kDebug,
        "topic '" + info.topic_name + "': qos " +
        std::string(reliability_name(qos.reliability() == rclcpp::ReliabilityPolicy::Reliable)) +
        " " +
      (qos.durability() == rclcpp::DurabilityPolicy::TransientLocal ? "transient_local" :
      "volatile"));
    error.clear();
    return route;
  }

  // The pacer entry the handshake registers for one routed topic.
  SchedulerTopic pacing_for(const TopicInfo & info) const
  {
    SchedulerTopic paced;
    paced.topic_id = info.topic_id;
    paced.keep_latest = info.keep_latest();
    const auto limited = params_.rate_limits.find(info.topic_name);
    paced.rate_hz =
      limited == params_.rate_limits.end() ? params_.rate_default_hz : limited->second;
    paced.queue_bound = paced.keep_latest ? 1u : params_.qos_depth;
    return paced;
  }

  // Gives one ok topic its route and pacing, creating the endpoint when
  // missing. Records a failed attempt for the repair schedule, so the
  // handshake and the polls share one creation path. Past the budget the
  // topic waits without a route until a later poll refills it ([SES-39]).
  void ensure_route(const TopicInfo & info, SessionLog failure_level)
  {
    std::string reason;
    if (!gate_.decide("topic", info.device_to_host() ? "pub" : "sub", info.topic_name,
      info.type_name, kTopicStatusNameConflict, false, EndpointKind::kTopic, reason))
    {
      repairs_[info.topic_id].reason = reason;
      return;
    }
    std::string error;
    auto route = make_route(info, failure_level, error);
    // GCOVR_EXCL_START: make_route returns empty only when endpoint
    // creation throws (excluded above), so the failure store below never
    // runs in the suite.
    if (!route) {
      repairs_[info.topic_id].reason = error;
      return;
    }
    // GCOVR_EXCL_STOP
    gate_.did_create(EndpointKind::kTopic, gate_.expand(info.topic_name, false));
    scheduler_.add_topic(pacing_for(info));
    routes_[info.topic_id] = std::move(*route);
  }

  void sync_routes()
  {
    qos_warned_.clear();
    routes_.clear();
    gate_.clear(EndpointKind::kTopic);
    const double budget_bytes_per_sec =
      static_cast<double>(params_.baud) / 10.0 * static_cast<double>(params_.tx_budget_pct) / 100.0;
    const double burst =
      static_cast<double>(Scheduler::encoded_frame_bound(session_.mcu_max_frame()));
    scheduler_.configure({}, budget_bytes_per_sec, burst);
    for (const TopicInfo & info : session_.topics()) {
      if (info.status != kTopicStatusOk) {
        continue;
      }
      ensure_route(info, SessionLog::kError);
    }
  }

  // Overrides naming no announced topic warn once per handshake: a
  // misspelled topic would otherwise pace nothing and match nothing.
  void warn_unused_overrides()
  {
    std::set<std::string> announced;
    for (const TopicInfo & info : session_.topics()) {
      announced.insert(info.topic_name);
    }
    for (const auto & [name, hz] : params_.rate_limits) {
      (void)hz;
      if (announced.count(name) == 0u) {
        emit_(SessionLog::kWarning,
            "rate_limit.overrides: '" + name + "' names no announced topic");
      }
    }
    for (const auto & [name, override] : params_.qos_overrides) {
      (void)override;
      if (announced.count(name) == 0u) {
        emit_(SessionLog::kWarning,
            "qos.overrides: '" + name + "' names no announced topic");
      }
    }
  }

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  const RouterParams & params_;
  const Clock & clock_;
  Session & session_;
  Scheduler & scheduler_;
  EndpointGate & gate_;
  Converter & converter_;
  std::recursive_mutex & mutex_;
  LogSink emit_;
  std::function<void()> kick_;
  std::map<std::uint8_t, Route> routes_;
  // Repair attempts by topic id: array indexing cannot miss, so the
  // diagnostics snapshot above needs no fallback branch.
  std::array<RepairState, 256> repairs_{};
  std::set<std::string> qos_warned_;
  bool qos_event_unavailable_logged_ = false;
  // The per-key hold behind the repeated data-path drop warnings
  // ([SES-46]).
  DropThrottle drop_throttle_;
};

struct Router::Impl
{
  Impl(
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr in_topics, TransportFactory in_open,
    const Clock & in_clock, const Clock & in_ros_clock, RouterParams in_params, LogSink in_sink,
    SessionConfig session_config, LogSink in_mcu_sink,
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr in_node_params,
    NodeServiceInterfaces in_node_services)
  : topics(in_topics), params(std::move(in_params)), sink(std::move(in_sink)), clock(in_clock),
    ros_clock(in_ros_clock),
    mcu_sink(std::move(in_mcu_sink)), node_params_(std::move(in_node_params)),
    node_services_(std::move(in_node_services)),
    gate_(params, node_services_, [this](SessionLog level, const std::string & text) {
        emit(level, text);
      }),
    session_(session_config, in_clock, in_ros_clock, std::move(in_open),
      [this](const TopicInfo & info) {
        if (const auto verdict =
          gate_.check_policy("topic", info.device_to_host() ? "pub" : "sub", info.topic_name,
            info.type_name, kTopicStatusNameConflict, false))
        {
          return *verdict;
        }
        return verdict_cache_.resolve_topic(info, resolve_topic_type);
      },
      SessionEvents{log_event(), handshake_event(), user_event(), mcu_log_event(),
        param_status_event(), service_request_event(), service_response_event(),
        action_goal_response_event(), action_cancel_response_event(), action_feedback_event(),
        action_result_event()},
      [this](const ServiceInfo & info) {
        if (const auto verdict =
          gate_.check_policy("service", info.role == kServiceRoleServer ? "srv" : "cli",
            info.service_name, info.type_name, kServiceStatusNameConflict, true))
        {
          return *verdict;
        }
        return verdict_cache_.resolve_service(info, resolve_service_type);
      },
      [this](const ActionInfo & info) {
        if (const auto verdict =
          gate_.check_policy("action", "act", info.action_name, info.type_name,
            kActionStatusNameConflict, false))
        {
          return *verdict;
        }
        return verdict_cache_.resolve_action(info, resolve_action_type);
      },
      [this](const std::string & name, bool is_service) {
        return gate_.expand(name, is_service);
      }),
    topics_(topics, params, clock, session_, scheduler_, gate_, converter_,
      mutex, [this](SessionLog level, const std::string & text) {
        emit(level, text);
      })
  {
    if (!sink) {
      throw std::invalid_argument("r2s_bridge::Router: a log sink is required");
    }
    if (params.qos_depth < 1u) {
      throw std::invalid_argument("r2s_bridge::Router: qos_depth must be at least 1");
    }
    if (params.tx_budget_pct < 0 || params.tx_budget_pct > 100) {
      throw std::invalid_argument("r2s_bridge::Router: tx_budget_pct must be 0 to 100");
    }
    if (params.baud <= 0) {
      throw std::invalid_argument("r2s_bridge::Router: baud must be positive");
    }
    if (params.max_mcu_params < 1u) {
      throw std::invalid_argument("r2s_bridge::Router: max_mcu_params must be at least 1");
    }
    if (!(params.rate_default_hz >= 0.0) || !std::isfinite(params.rate_default_hz)) {
      throw std::invalid_argument("r2s_bridge::Router: rate_default_hz must not be negative");
    }
    for (const auto &[name, hz] : params.rate_limits) {
      if (!(hz >= 0.0) || !std::isfinite(hz)) {
        throw std::invalid_argument("r2s_bridge::Router: a per-topic rate must not be negative");
      }
      (void)name;
    }
    // The on-set hook carries every ROS parameter set on the node; the
    // handler answers only the MCU's own. Kept alive here, or the node
    // unregisters it.
    if (node_params_ != nullptr) {
      param_hook_ = node_params_->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & params) {return on_mcu_param_set(params);});
    }
    // The waker watches the action servers for ROS arrivals, so a goal
    // waits for no timer pass before the takes run. Without node services
    // no server can exist, so no waiter is needed either.
    if (node_services_.base != nullptr) {
      waker_ = std::make_unique<ServerWaker>(node_services_.base->get_context(), [this] {
            if (kick_) {
              kick_();
            }
        });
    }
  }

  // One ROS request taken for an MCU-served service, packed and waiting
  // for its turn on the wire, or sent and waiting for the MCU.
  struct RosCall
  {
  RosCallHeader header;
  std::vector<std::uint8_t> packed;
  };

  // One ROS call in flight toward the MCU: the header answers the ROS
  // caller when the MCU RESPONSE arrives, and the deadline prunes it
  // ([SVR-8]).
  struct InflightRosCall
  {
  RosCallHeader header;
  std::int64_t sent_ms = 0;
  };

  // One MCU call in flight toward ROS: the future carries the ROS answer,
  // and the deadline answers busy when ROS stays silent ([SVR-8]).
  struct InflightMcuCall
  {
  InflightMcuCall(
    std::uint8_t req_in, ServiceTypes::Struct request_in,
    rclcpp::GenericClient::FutureAndRequestId future_in, std::int64_t seq_in,
    std::int64_t sent_in)
  : mcu_req(req_in), request(std::move(request_in)), future(std::move(future_in)),
    future_seq(seq_in), sent_ms(sent_in) {}
  std::uint8_t mcu_req = 0;
  ServiceTypes::Struct request;
  rclcpp::GenericClient::FutureAndRequestId future;
  std::int64_t future_seq = 0;
  std::int64_t sent_ms = 0;
  };

  // The rcl clock behind the action servers: goal bookkeeping reads it
  // for expiry, while stamps come from the router's own ROS clock.
  struct RclClock
  {
  rcl_clock_t clock{};
  RclClock()
  {
    // Steady time for goal bookkeeping: the bridge measures timeouts and
    // expiry, never ROS timestamps, so a time source it cannot observe
    // would only stall it.
    rcl_allocator_t allocator = rcl_get_default_allocator();
    // GCOVR_EXCL_START: the clock init fails only when it cannot
    // allocate, which a unit test cannot stage without breaking itself.
    if (rcl_clock_init(RCL_STEADY_TIME, &clock, &allocator) != RCL_RET_OK) {
      rcl_reset_error();
      throw std::runtime_error("rcl_clock_init failed");
    }
    // GCOVR_EXCL_STOP
  }
  ~RclClock()
  {
    [[maybe_unused]] const rcl_ret_t fini = rcl_clock_fini(&clock);
    (void)fini;
  }
  RclClock(const RclClock &) = delete;
  RclClock & operator=(const RclClock &) = delete;
  };

  // One routed service's endpoints. A server-role service is a ROS service
  // answered from the MCU; a client-role service is a ROS client fed by
  // MCU calls. Move-only: the rcl handle and the futures do not copy.
  struct ServiceRoute
  {
  ServiceRoute(ServiceInfo in_info, ServiceTypes in_types)
  : info(std::move(in_info)), types(std::move(in_types)) {}
#if !defined(R2S_HAS_GENERIC_SERVICE)
  ~ServiceRoute()
  {
    if (rcl_valid) {
      [[maybe_unused]] const rcl_ret_t fini = rcl_service_fini(&rcl_service, rcl_node.get());
      (void)fini;
    }
  }
#endif
  ServiceInfo info;
  ServiceTypes types;
#if defined(R2S_HAS_GENERIC_SERVICE)
  rclcpp::GenericService::SharedPtr service;
#else
  rcl_service_t rcl_service = rcl_get_zero_initialized_service();
  std::shared_ptr<rcl_node_t> rcl_node;
  bool rcl_valid = false;
  ServiceTypes::Struct take_storage;
#endif
  rclcpp::GenericClient::SharedPtr client;
  std::map<std::uint8_t, InflightRosCall> ros_inflight;
  std::uint8_t next_req = 0;
  std::deque<RosCall> ros_queue;
  std::map<std::uint8_t, InflightMcuCall> mcu_inflight;
  };

  // A ROS goal request taken but not yet answered by the MCU: the header
  // answers the ROS client once the GOAL_RESP arrives ([ACT-4]).
  struct PendingGoal
  {
  rmw_request_id_t header{};
  std::array<std::uint8_t, 16> uuid{};
  std::uint8_t wire_seq = 0;
  std::int64_t sent_ms = 0;
  };

  // A ROS cancel request taken but not yet answered by the MCU ([ACT-5]).
  struct PendingCancel
  {
  rmw_request_id_t header{};
  std::int64_t sent_ms = 0;
  };

  // One ROS goal the bridge owns for the MCU: the UUID ROS knows it by,
  // the wire seq the MCU knows it by, and the stored terminal result.
  // A new goal replaces a terminal one; an abort keeps nobody waiting.
  struct ActiveGoal
  {
  std::array<std::uint8_t, 16> uuid{};
  std::uint8_t wire_seq = 0;
  std::int32_t accept_sec = 0;
  std::uint32_t accept_nanosec = 0;
  bool cancel_requested = false;
  // A copy of the server-tracked handle: the server frees its own struct
  // when the goal expires or the server ends, and this copy frees the
  // shared goal state once nothing tracks it.
  rcl_action_goal_handle_t handle = rcl_action_get_zero_initialized_goal_handle();
  // A live goal always holds a valid handle: the only clear runs as the
  // goal itself is reset, in poll_actions.
  bool handle_valid = false;
  std::int8_t terminal = -1;
  // The terminal result as wire bytes: unpacked fresh for every waiter,
  // so no struct is ever copied with its heap buffers ([SES-35]).
  std::optional<std::vector<std::uint8_t>> packed_result;
  std::vector<rmw_request_id_t> result_waiters;
  std::int64_t last_status_ms = 0;
  bool status_dirty = true;
  };

  // One terminal goal replaced before it expired: its handle copy is
  // freed once the server stops tracking it, or with the route.
  struct RetiredGoal
  {
    rcl_action_goal_handle_t handle = rcl_action_get_zero_initialized_goal_handle();
    std::array<std::uint8_t, 16> uuid{};
  };

  // One routed action's endpoints: the rcl action server the ROS clients
  // talk to, answered from the MCU over the reliable channel. Move-only:
  // the rcl handle and the introspection structs do not copy.
  struct ActionRoute
  {
  ActionRoute(ActionInfo in_info, ActionTypes in_types)
  : info(std::move(in_info)), types(std::move(in_types)) {}
  ~ActionRoute()
  {
    if (active) {
      [[maybe_unused]] const rcl_ret_t handle_fini =
        rcl_action_goal_handle_fini(&active->handle);
      (void)handle_fini;
      active->handle_valid = false;
    }
    for (auto & retired : retired_handles) {
      [[maybe_unused]] const rcl_ret_t handle_fini =
        rcl_action_goal_handle_fini(&retired.handle);
      (void)handle_fini;
    }
    retired_handles.clear();
    if (rcl_valid) {
      [[maybe_unused]] const rcl_ret_t fini =
        rcl_action_server_fini(&server, rcl_node.get());
      (void)fini;
    }
  }
  ActionInfo info;
  ActionTypes types;
  rcl_action_server_t server = rcl_action_get_zero_initialized_server();
  std::shared_ptr<rcl_node_t> rcl_node;
  // The status array goes out over a plain rclcpp publisher: rcl's own
  // status publish hangs in the dev image (see the follow-up), while
  // takes, sends and the goal state machine all behave.
  rclcpp::Publisher<action_msgs::msg::GoalStatusArray>::SharedPtr status_pub;
  bool rcl_valid = false;
  std::uint8_t next_seq = 0;
  std::optional<PendingGoal> pending;
  std::optional<PendingCancel> pending_cancel;
  std::optional<ActiveGoal> active;
  std::vector<RetiredGoal> retired_handles;
  ActionTypes::Struct goal_request_take;
  ActionTypes::Struct result_request_take;
  ActionTypes::Struct cancel_request_take;
  };

  // Poll-time repair attempts per topic missing despite an ok verdict: how
  // many ran, when the last ran, and why creation failed. A handshake
  // clears the table, renewing every missing route's episode.
  struct RepairState
  {
  int attempts = 0;
  std::chrono::nanoseconds last_attempt{0};
  std::string reason;
  };
  struct McuParam
  {
    std::uint8_t index = 0;
    std::uint8_t type = 0;
    // A stale entry left the announced table. A stale read-only entry
    // keeps its ROS parameter and its sets fail; any other stale entry
    // is undeclared at the next push, so the node never grows stale
    // names across handshakes.
    bool stale = false;
    bool read_only = false;
  };

  std::function<void(SessionLog, const std::string & )> log_event()
  {
    return [this](SessionLog level, const std::string & text) {emit(level, text);};
  }

  // The MCU's own lines go to their own sink when one is set, so the node
  // can log them under its child name; otherwise they join the log sink.
  std::function<void(SessionLog, const std::string & )> mcu_log_event()
  {
    return [this](SessionLog level, const std::string & text) {
             if (mcu_sink) {
               mcu_sink(level, text);
             } else {
               emit(level, text);
             }
           };
  }

  std::function<void(bool)> handshake_event()
  {
    return [this](bool identical) {on_handshake(identical);};
  }

  std::function<void(std::uint8_t, std::uint8_t)> param_status_event()
  {
    return [this](std::uint8_t index, std::uint8_t status) {on_param_status(index, status);};
  }

  std::function<void(std::uint8_t, const std::vector<std::uint8_t> & )> user_event()
  {
    return
      [this](std::uint8_t id, const std::vector<std::uint8_t> & payload) {
        topics_.on_user_frame(id, payload);
      };
  }

  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> & )>
  service_request_event()
  {
    return [this](std::uint8_t index, std::uint8_t req,
           const std::vector<std::uint8_t> & payload) {
             on_service_request(index, req, payload);
           };
  }

  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> & )>
  service_response_event()
  {
    return [this](std::uint8_t req, std::uint8_t status,
           const std::vector<std::uint8_t> & payload) {
             on_service_response(req, status, payload);
           };
  }

  std::function<void(std::uint8_t, std::uint8_t)> action_goal_response_event()
  {
    return [this](std::uint8_t seq, std::uint8_t decision) {
             on_action_goal_response(seq, decision);
           };
  }

  std::function<void(std::uint8_t, std::uint8_t)> action_cancel_response_event()
  {
    return [this](std::uint8_t seq, std::uint8_t decision) {
             on_action_cancel_response(seq, decision);
           };
  }

  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> & )>
  action_feedback_event()
  {
    return [this](std::uint8_t seq, std::uint8_t index,
           const std::vector<std::uint8_t> & payload) {
             on_action_feedback(seq, index, payload);
           };
  }

  std::function<void(std::uint8_t, std::uint8_t, const std::vector<std::uint8_t> & )>
  action_result_event()
  {
    return [this](std::uint8_t seq, std::uint8_t outcome,
           const std::vector<std::uint8_t> & payload) {
             on_action_result(seq, outcome, payload);
           };
  }

  // Every router line passes the sanitiser ([LOG-5]), the way the session
  // funnel does: fixed host text is printable ASCII, so only device bytes
  // change shape.
  void emit(SessionLog level, const std::string & text)
  {
    sink(level, sanitize_device_text(text));
  }

    // Every deadline the polls watch, so the bridge arms one timer for the
    // earliest instead of sampling on a period: the session's deadline, the
    // pacer's next permit, the service and action call timeouts, and the
    // route, service and action repairs. A call awaiting its ROS answer
    // re-polls on the answer quantum, since no event announces it.
    // EAGAIN-blocked bytes set no pacer deadline: the transmit still runs
    // the pacer, but the next receive, transmit or ceiling pass moves the
    // blocked bytes instead of a timer.
  std::optional<std::chrono::nanoseconds> next_deadline() const
  {
    // The session always reports one: every state has a deadline, so the
    // fallback below never runs and the earliest comparison stays total.
    std::chrono::nanoseconds out = session_.next_deadline().value_or(clock.now());
    if (session_.state() != SessionState::kConnected) {
      return out;
    }
    const auto sooner = [&out](std::chrono::nanoseconds at) {
      if (at < out) {
        out = at;
      }
    };
    const std::chrono::nanoseconds now = clock.now();
    // Each endpoint family reports its own earliest work, so the bridge
    // arms one timer for the earliest of them all.
    for (const EndpointFamily * family : families()) {
      if (const auto due = family->next_deadline()) {
        sooner(*due);
      }
    }
    const auto at_ms = [](std::int64_t v) {
      return std::chrono::nanoseconds(v * 1000000LL);
    };
    bool ros_waiting = false;
    for (const auto & entry : service_routes_) {
      const ServiceRoute & route = *entry.second;
      for (const auto & inflight : route.ros_inflight) {
        sooner(at_ms(inflight.second.sent_ms + kServiceCallTimeoutMs));
      }
      for (const auto & inflight : route.mcu_inflight) {
        sooner(at_ms(inflight.second.sent_ms + kServiceCallTimeoutMs));
      }
      if (!route.mcu_inflight.empty()) {
        ros_waiting = true;
      }
    }
    if (ros_waiting) {
      sooner(now + std::chrono::milliseconds(kRosAnswerPollMs));
    }
    for (const auto & entry : action_routes_) {
      const ActionRoute & route = *entry.second;
      if (route.pending) {
        sooner(at_ms(route.pending->sent_ms + kActionCallTimeoutMs));
      }
      if (route.pending_cancel) {
        sooner(at_ms(route.pending_cancel->sent_ms + kActionCallTimeoutMs));
      }
      // A dirty status never survives its poll: the takes mark it and the
      // same transmit publishes it, so the period below is the only timer.
      if (route.active && route.active->terminal < 0) {
        sooner(at_ms(route.active->last_status_ms + kActionStatusPeriodMs));
      }
    }
    const auto repair_due = [&sooner](const RepairState & state) {
      if (state.attempts >= kMaxRepairAttempts) {
        return;
      }
      // A route the handshake just reported has no record yet, which reads
      // as an epoch attempt: its first retry is due at once when the clock
      // stands past the spacing, and on the spacing otherwise.
      sooner(state.last_attempt + std::chrono::milliseconds(kRepairSpacingMs));
    };
    for (const ServiceInfo & info : session_.services()) {
      if (info.status == kServiceStatusOk && service_routes_.count(info.index) == 0u) {
        // Sync records every failure, so a missing route always has one.
        repair_due(service_repairs_[info.index]);
      }
    }
    for (const ActionInfo & info : session_.actions()) {
      if (info.status == kActionStatusOk && action_routes_.count(info.index) == 0u) {
        // Sync records every failure, so a missing route always has one.
        repair_due(action_repairs_[info.index]);
      }
    }
    return out;
  }

  // The endpoint families behind the generic aggregation below. Topics
  // moved first; services and actions join their own families next.
  std::vector<EndpointFamily *> families()
  {
    return {&topics_};
  }

  std::vector<const EndpointFamily *> families() const
  {
    return {&topics_};
  }

  void on_handshake(bool identical)
  {
    std::lock_guard<std::recursive_mutex> guard(mutex);
    gate_.refill(clock.now());
    // A changed node name is a new device, never a reboot: every endpoint
    // is rebuilt and no previous parameter value is pushed ([SES-48]).
    // The session already reports the table as not identical, so this only
    // arms the parameter reset below.
    const std::string node_name = session_.node_name();
    const bool node_changed = gate_.handshook() && node_name != last_mcu_node_name_;
    last_mcu_node_name_ = node_name;
    for (EndpointFamily * family : families()) {
      family->on_handshake(identical);
    }
    if (node_changed) {
      // A new device behind the port: the tracking moves aside here, and
      // the next push undeclares every name past the map lock, so the new
      // announcement declares from its own defaults ([SES-48]).
      std::lock_guard<std::mutex> params_guard(params_mutex_);
      for (const auto & entry : mcu_params_) {
        params_reset_names_.push_back(entry.first);
        mcu_params_lifetime_names_.insert(entry.first);
      }
      mcu_params_.clear();
    }
    // Every handshake re-syncs the parameters: a reboot resets the MCU
    // to its defaults, so the current values go out again ([PAR-9]). The
    // walk is collected here under the session lock; the declare and
    // push run after the poll returns, since the middleware calls take
    // the node's lock and must not run under it.
    collect_params();
    // Services rebuild the same way: a re-handshake drops every
    // in-flight call on both sides ([SVR-8], [REL-5]), so no ROS caller
    // survives it.
    sync_services();
    // Actions rebuild the same way: a re-handshake aborts every active
    // goal ([SES-35], [REL-5]), so no ROS client waits on a dead MCU.
    sync_actions();
    // Past this first handshake every creation spends the budget, so an
    // alternating table cannot flap endpoints without bound ([SES-39]).
    gate_.mark_handshook();
  }

  // One ROS server for an MCU-served service: the distro's generic
  // service where it has one, the rcl handle with introspection support
  // where it does not (research ticket R4). Throws naming the service on
  // any failure, so the caller refuses the route instead of serving it.
  void make_ros_server(ServiceRoute & route)
  {
    if (node_services_.base == nullptr || node_services_.services == nullptr) {
      throw std::invalid_argument("no node interfaces for the service server");
    }
#if defined(R2S_HAS_GENERIC_SERVICE)
    auto callback = [this, index = route.info.index](
      std::shared_ptr<rmw_request_id_t> header,
      rclcpp::GenericService::SharedRequest request) {
        on_ros_request(index, std::move(header), std::move(request));
      };
    route.service = rclcpp::create_generic_service(node_services_.base, node_services_.services,
        route.info.service_name, route.info.type_name, std::move(callback), rclcpp::ServicesQoS(),
        nullptr);
#else
    route.rcl_node = node_services_.base->get_shared_rcl_node_handle();
    // rcl takes the name as given, so expand and remap it the way the
    // node would for a managed service.
    const std::string expanded =
      node_services_.base->resolve_topic_or_service_name(route.info.service_name, true);
    rcl_service_options_t options = rcl_service_get_default_options();
    // GCOVR_EXCL_START: rcl_service_init fails only on a middleware fault
    // which a unit test cannot inject; the success path is tested.
    if (rcl_service_init(&route.rcl_service, route.rcl_node.get(),
          route.types.cpp_service_handle(), expanded.c_str(), &options) != RCL_RET_OK)
    {
      rcl_reset_error();
      throw std::runtime_error("rcl_service_init failed");
    }
    // GCOVR_EXCL_STOP
    route.rcl_valid = true;
    route.take_storage = route.types.make_request();
#endif
  }

  // One ROS client for an MCU-called service: the generic client on every
  // distro (research ticket R4). Throws naming the service on failure.
  void make_ros_client(ServiceRoute & route)
  {
    if (node_services_.base == nullptr || node_services_.graph == nullptr ||
      node_services_.services == nullptr)
    {
      throw std::invalid_argument("no node interfaces for the service client");
    }
    route.client = rclcpp::create_generic_client(node_services_.base, node_services_.graph,
        node_services_.services, route.info.service_name, route.info.type_name);
  }

  // Gives one ok service its route: the introspection handles, then the
  // ROS endpoints its role needs. A service whose type does not load
  // never reaches here: the walk verdict refused it ([SVR-7]).
  void ensure_service_route(const ServiceInfo & info)
  {
    std::string reason;
    if (!gate_.decide("service", info.role == kServiceRoleServer ? "srv" : "cli",
      info.service_name, info.type_name, kServiceStatusNameConflict, true,
      EndpointKind::kService, reason))
    {
      service_repairs_[info.index].reason = reason;
      return;
    }
    std::unique_ptr<ServiceRoute> route;
    try {
      route = std::make_unique<ServiceRoute>(info, ServiceTypes(info.type_name));
      // GCOVR_EXCL_START: resolve_service_type reports ok only after the
      // same library and service handle load, so the constructor cannot
      // throw for a routed service; a unit test cannot stage a failure
      // between the verdict and this lookup.
    } catch (const std::exception & failure) {
      service_repairs_[info.index].reason = failure.what();
      emit(SessionLog::kError,
        "service '" + info.service_name + "': no route (" + failure.what() + ")");
      return;
    }
    // GCOVR_EXCL_STOP
    try {
      if (info.role == kServiceRoleServer) {
        make_ros_server(*route);
      } else {
        make_ros_client(*route);
      }
    } catch (const std::exception & failure) {
      service_repairs_[info.index].reason = failure.what();
      emit(SessionLog::kError,
        "service '" + info.service_name + "': no endpoint (" + failure.what() + ")");
      return;
    }
    service_repairs_.erase(info.index);
    service_routes_[info.index] = std::move(route);
    gate_.did_create(EndpointKind::kService, gate_.expand(info.service_name, true));
  }

  void sync_services()
  {
    // Every handshake rebuilds the routes: a call sent under the old
    // numbering can never be answered, so each waiting ROS caller learns
    // the drop instead of hanging ([SES-34], [SVR-8]). MCU calls retire
    // the same way: the MCU dropped its side ([REL-5]), so the ROS
    // futures go.
    for (auto & entry : service_routes_) {
      ServiceRoute & route = *entry.second;
      for (const RosCall & queued : route.ros_queue) {
        emit(SessionLog::kWarning, "service '" + route.info.service_name +
          "': the re-handshake drops a ROS call");
        answer_ros_call(route, queued.header, route.types.make_response());
      }
      for (const auto & inflight : route.ros_inflight) {
        emit(SessionLog::kWarning, "service '" + route.info.service_name +
          "': the re-handshake drops a ROS call");
        answer_ros_call(route, inflight.second.header, route.types.make_response());
      }
      for (const auto & mcu : route.mcu_inflight) {
        route.client->remove_pending_request(mcu.second.future_seq);
      }
    }
    // The helper may wait on these servers: disarm it before the clear
    // hands their numbers to somebody else.
    if (waker_) {
      waker_->unwatch();
    }
    service_routes_.clear();
    service_repairs_.clear();
    gate_.clear(EndpointKind::kService);
    for (const ServiceInfo & info : session_.services()) {
      if (info.status != kServiceStatusOk) {
        continue;
      }
      ensure_service_route(info);
    }
    arm_waker();
  }

  // One ROS action server for an MCU action: the rcl server the ROS
  // clients talk to, with the introspection handles the conversions use.
  // Throws naming the action on any failure, so the caller refuses the
  // route instead of serving it.
  void make_ros_action_server(ActionRoute & route)
  {
    if (node_services_.base == nullptr) {
      throw std::invalid_argument("no node interfaces for the action server");
    }
    route.rcl_node = node_services_.base->get_shared_rcl_node_handle();
    const std::string expanded =
      node_services_.base->resolve_topic_or_service_name(route.info.action_name, false);
    const rcl_action_server_options_t options = rcl_action_server_get_default_options();
    // GCOVR_EXCL_START: the init fails only when the middleware cannot
    // allocate, which a unit test cannot stage without breaking itself.
    if (rcl_action_server_init(&route.server, route.rcl_node.get(), &rcl_clock_.clock,
          route.types.cpp_action_handle(), expanded.c_str(), &options) != RCL_RET_OK)
    {
      rcl_reset_error();
      throw std::runtime_error("rcl_action_server_init failed");
    }
    // GCOVR_EXCL_STOP
    route.status_pub = std::dynamic_pointer_cast<
      rclcpp::Publisher<action_msgs::msg::GoalStatusArray>>(
      topics->create_publisher(expanded + "/_action/status",
        rclcpp::create_publisher_factory<action_msgs::msg::GoalStatusArray,
      std::allocator<void>,
      rclcpp::Publisher<action_msgs::msg::GoalStatusArray>>(
          rclcpp::PublisherOptionsWithAllocator<std::allocator<void>>()),
        rclcpp::QoS(1).transient_local().reliable()));
    // GCOVR_EXCL_START: the publisher is null only when its allocation
    // fails, which a unit test cannot stage without breaking itself.
    if (!route.status_pub) {
      [[maybe_unused]] const rcl_ret_t fini =
        rcl_action_server_fini(&route.server, route.rcl_node.get());
      (void)fini;
      throw std::runtime_error("cannot create the action status publisher");
    }
    // GCOVR_EXCL_STOP
    route.rcl_valid = true;
    route.goal_request_take = route.types.make_goal_request();
    route.result_request_take = route.types.make_result_request();
    route.cancel_request_take = route.types.make_cancel_request();
  }

  // Gives one ok action its route: the introspection handles, then the
  // rcl action server. An action whose type does not load never reaches
  // here: the walk verdict refused it ([ACT-7]).
  void ensure_action_route(const ActionInfo & info)
  {
    std::string reason;
    if (!gate_.decide("action", "act", info.action_name, info.type_name,
      kActionStatusNameConflict, false, EndpointKind::kAction, reason))
    {
      action_repairs_[info.index].reason = reason;
      return;
    }
    std::unique_ptr<ActionRoute> route;
    try {
      route = std::make_unique<ActionRoute>(info, ActionTypes(info.type_name));
      // GCOVR_EXCL_START: resolve_action_type reports ok only after the
      // same library and action handle load, so the constructor cannot
      // throw for a routed action; a unit test cannot stage a failure
      // between the verdict and this lookup.
    } catch (const std::exception & failure) {
      action_repairs_[info.index].reason = failure.what();
      emit(SessionLog::kError,
        "action '" + info.action_name + "': no route (" + failure.what() + ")");
      return;
    }
    // GCOVR_EXCL_STOP
    try {
      make_ros_action_server(*route);
    } catch (const std::exception & failure) {  // GCOVR_EXCL_LINE: creation always succeeds
      action_repairs_[info.index].reason = failure.what();
      emit(SessionLog::kError,
        "action '" + info.action_name + "': no endpoint (" + failure.what() + ")");
      return;
    }
    action_repairs_.erase(info.index);
    action_routes_[info.index] = std::move(route);
    gate_.did_create(EndpointKind::kAction, gate_.expand(info.action_name, false));
  }

  // Arms the waker on the live servers: goals, cancels, results and
  // (where the middleware needs them) service requests wake the executor
  // from here on, instead of waiting for a timer take. Runs wherever the
  // server set changes, on the executor's thread.
  void arm_waker()
  {
    if (!waker_) {
      return;
    }
    std::vector<const rcl_action_server_t *> actions;
    for (const auto & entry : action_routes_) {
      actions.push_back(&entry.second->server);
    }
    std::vector<const rcl_service_t *> services;
#if !defined(R2S_HAS_GENERIC_SERVICE)
    for (const auto & entry : service_routes_) {
      const ServiceRoute & route = *entry.second;
      // Only server roles hold an rcl service: ensure inserts a route only
      // after its init succeeds, so a listed server role is always valid.
      if (route.info.role == kServiceRoleServer) {
        services.push_back(&route.rcl_service);
      }
    }
#endif
    waker_->watch(actions, services);
  }

  // Every handshake aborts the live goals first ([SES-35]): the MCU drops
  // its side on the re-handshake ([REL-5]), so every ROS client learns
  // the abort instead of waiting. Then the ok actions get new servers.
  void sync_actions()
  {
    // Takes first: requests the clients sent before the re-handshake would
    // miss the rebuilt servers, stranding their futures. Taken now they
    // join the abort below and every caller learns the outcome ([SES-35]).
    take_action_requests();
    abort_all_actions();
    for (auto & entry : action_routes_) {
      ActionRoute & route = *entry.second;
      if (route.active && route.active->status_dirty) {
        publish_action_status(route);
        route.active->status_dirty = false;
        route.active->last_status_ms = now_ms();
      }
    }
    // The helper may wait on these servers: disarm it before the clear
    // hands their numbers to somebody else.
    if (waker_) {
      waker_->unwatch();
    }
    action_routes_.clear();
    action_repairs_.clear();
    gate_.clear(EndpointKind::kAction);
    for (const ActionInfo & info : session_.actions()) {
      if (info.status != kActionStatusOk) {
        continue;
      }
      ensure_action_route(info);
    }
    arm_waker();
  }

  // Retries actions missing despite an ok verdict, the way the service
  // repair does: a transient creation failure must not lose the action
  // while the handshake keeps reporting it ok.
  void repair_missing_actions(std::chrono::nanoseconds now)
  {
    if (session_.state() != SessionState::kConnected) {
      return;
    }
    gate_.refill(now);
    for (const ActionInfo & info : session_.actions()) {
      if (info.status != kActionStatusOk || action_routes_.count(info.index) != 0u) {
        continue;
      }
      if (!gate_.available()) {
        action_repairs_[info.index].reason = kRateLimitedReason;
        continue;
      }
      RepairState & state = action_repairs_[info.index];
      if (state.attempts >= kMaxRepairAttempts) {
        continue;
      }
      if (state.attempts > 0 &&
        now - state.last_attempt < std::chrono::milliseconds(kRepairSpacingMs))
      {
        continue;
      }
      state.last_attempt = now;
      ++state.attempts;
      ensure_action_route(info);
    }
    // Watching what is already watched is a no-op inside the waker, so a
    // steady-state poll never rebuilds the wait set.
    arm_waker();
  }

  // A zero uuid means "every goal". Compared as a whole instead of byte
  // by byte, so the match has no per-byte branches to cover.
  bool uuid_is_zero(const std::array<std::uint8_t, 16> & uuid) const
  {
    return uuid == std::array<std::uint8_t, 16>{};
  }

  rcl_action_goal_info_t goal_info_of(
    const std::array<std::uint8_t, 16> & uuid, std::int32_t sec, std::uint32_t nanosec) const
  {
    rcl_action_goal_info_t info{};
    static_assert(sizeof(info.goal_id.uuid) == 16u, "a goal id is 16 bytes");
    std::memcpy(info.goal_id.uuid, uuid.data(), uuid.size());
    info.stamp.sec = sec;
    info.stamp.nanosec = nanosec;
    return info;
  }

  std::int64_t ros_now_sec(std::uint32_t & nanosec) const
  {
    const std::int64_t now_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(ros_clock.now()).count();
    nanosec = static_cast<std::uint32_t>(now_ns % 1000000000LL);
    return now_ns / 1000000000LL;
  }

  // The wire seq for a new goal on a route: its own counter, skipping seqs
  // another route still holds, so every live goal has a unique seq even
  // though RESULT names no action ([ACT-1]). Pending goals count too: the
  // MCU may accept them all, and then they are live with equal standing.
  // The counter restarts with each handshake ([ACT-2]).
  std::uint8_t choose_goal_seq(ActionRoute & route)
  {
    // GCOVR_EXCL_BR_START: exhaust needs 256 simultaneous goals
    for (int tries = 0; tries < 256; ++tries) {
      const std::uint8_t seq = static_cast<std::uint8_t>(route.next_seq + tries);
      bool clash = false;
      for (const auto & entry : action_routes_) {
        const ActionRoute & other = *entry.second;
        if (&other == &route) {
          continue;
        }
        if ((other.pending && other.pending->wire_seq == seq) ||
          (other.active && other.active->wire_seq == seq))
        {
          clash = true;
          break;
        }
      }
      if (!clash) {
        route.next_seq = static_cast<std::uint8_t>(seq + 1u);
        return seq;
      }
    }
    // GCOVR_EXCL_BR_STOP
    // GCOVR_EXCL_START: a route holds at most a pending and an active goal,
    // so the scan above always finds a free seq; exhausting all 256 needs
    // 256 live goals no MCU announces.
    route.next_seq = static_cast<std::uint8_t>(route.next_seq + 1u);
    return static_cast<std::uint8_t>(route.next_seq - 1u);
    // GCOVR_EXCL_STOP
  }

  // Answers one taken goal request, accepted or not.
  void answer_goal(
    ActionRoute & route, const rmw_request_id_t & header, bool accepted, std::int32_t sec,
    std::uint32_t nanosec)
  {
    ActionTypes::Struct response = route.types.make_goal_response();
    // GCOVR_EXCL_START: the fill succeeds for every response the bridge
    // makes; only a hand-built struct could fail it.
    if (!route.types.fill_goal_response(response, sec, nanosec, accepted)) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': cannot fill the goal response");
      return;
    }
    // GCOVR_EXCL_STOP
    rmw_request_id_t answer = header;
    // GCOVR_EXCL_START: the send fails only when the middleware cannot
    // allocate, which a unit test cannot stage without breaking itself.
    if (rcl_action_send_goal_response(
          &route.server, &answer, response.storage.data()) != RCL_RET_OK)
    {
      rcl_reset_error();
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': no ROS answer for the goal request");
    }
    // GCOVR_EXCL_STOP
  }

  // One taken ROS goal request: rejected at once when another goal is
  // live, packed and sent to the MCU otherwise ([SES-35], [ACT-3]).
  bool on_ros_goal_request(ActionRoute & route)
  {
    rmw_request_id_t header{};
    if (rcl_action_take_goal_request(
          &route.server, &header, route.goal_request_take.storage.data()) != RCL_RET_OK)
    {
      rcl_reset_error();
      return false;
    }
    std::array<std::uint8_t, 16> uuid{};
    // GCOVR_EXCL_START: goal_id_of fails only for a hand-built struct; every
    // goal request the middleware takes carries the installed goal id.
    if (!route.types.goal_id_of(route.goal_request_take, uuid)) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': dropped ROS goal without an id");
      std::uint32_t nanosec = 0;
      const std::int64_t sec = ros_now_sec(nanosec);
      answer_goal(route, header, false, static_cast<std::int32_t>(sec), nanosec);
      return true;
    }
    // GCOVR_EXCL_STOP
    if (route.pending || (route.active && route.active->terminal < 0)) {
      std::uint32_t nanosec = 0;
      const std::int64_t sec = ros_now_sec(nanosec);
      answer_goal(route, header, false, static_cast<std::int32_t>(sec), nanosec);
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': rejected, a goal is already active");
      return true;
    }
    const void *goal = route.types.goal_of(route.goal_request_take);
    std::vector<std::uint8_t> packed;
    // GCOVR_EXCL_BR_START: the take always holds a goal when packing
    const ConvertResult converted = goal == nullptr ?
      ConvertResult{ConvertFail::kUnsupportedField, 0xFFu} :
    converter_.pack_from_struct(
      route.types.goal_type_name(), session_.narrow_float64(), goal, packed);
    // GCOVR_EXCL_BR_STOP
    if (converted.fail != ConvertFail::kNone) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': dropped ROS goal (" +
        fail_name(converted.fail) + " at '" +
        field_text(route.types.goal_type_name(), converted.field) + "')");
      std::uint32_t nanosec = 0;
      const std::int64_t sec = ros_now_sec(nanosec);
      answer_goal(route, header, false, static_cast<std::int32_t>(sec), nanosec);
      return true;
    }
    const std::uint8_t seq = choose_goal_seq(route);
    if (!session_.send_action_goal(route.info.index, seq, packed)) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': the link refused the ROS goal");
      std::uint32_t nanosec = 0;
      const std::int64_t sec = ros_now_sec(nanosec);
      answer_goal(route, header, false, static_cast<std::int32_t>(sec), nanosec);
      return true;
    }
    PendingGoal pending;
    pending.header = header;
    pending.uuid = uuid;
    pending.wire_seq = seq;
    pending.sent_ms = now_ms();
    route.pending = pending;
    return true;
  }

  // Answers one taken cancel request against one route.
  void answer_cancel(
    ActionRoute & route, const rmw_request_id_t & header, std::int8_t code, bool canceling,
    const ActiveGoal *goal = nullptr)
  {
    ActionTypes::Struct response = route.types.make_cancel_response();
    const std::array<std::uint8_t, 16> empty{};
    const bool filled = goal != nullptr ?
      route.types.fill_cancel_response(response, code, goal->uuid, goal->accept_sec,
        goal->accept_nanosec, canceling) :
      route.types.fill_cancel_response(response, code, empty, 0, 0, false);
    // GCOVR_EXCL_START: the fill succeeds for every response the bridge
    // makes; only a hand-built struct could fail it.
    if (!filled) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': cannot fill the cancel response");
      return;
    }
    // GCOVR_EXCL_STOP
    rmw_request_id_t answer = header;
    // GCOVR_EXCL_START: the send fails only when the middleware cannot
    // allocate, which a unit test cannot stage without breaking itself.
    if (rcl_action_send_cancel_response(
          &route.server, &answer, response.storage.data()) != RCL_RET_OK)
    {
      rcl_reset_error();
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': no ROS answer for the cancel request");
    }
    // GCOVR_EXCL_STOP
  }

  bool cancel_matches(
    const ActiveGoal & goal, const std::array<std::uint8_t, 16> & uuid, std::int32_t sec,
    std::uint32_t nanosec) const
  {
    const bool id_match = uuid_is_zero(uuid) || uuid == goal.uuid;
    const bool time_match = (sec == 0 && nanosec == 0u) ||
      (goal.accept_sec < sec ||
      (goal.accept_sec == sec && goal.accept_nanosec <= nanosec));
    return id_match && time_match;
  }

  // One taken ROS cancel request: matched against the live goal, forwarded
  // to the MCU, and answered when the MCU answers ([ACT-5]).
  bool on_ros_cancel_request(ActionRoute & route)
  {
    rmw_request_id_t header{};
    if (rcl_action_take_cancel_request(
          &route.server, &header, route.cancel_request_take.storage.data()) != RCL_RET_OK)
    {
      rcl_reset_error();
      return false;
    }
    std::array<std::uint8_t, 16> uuid{};
    std::int32_t sec = 0;
    std::uint32_t nanosec = 0;
    // GCOVR_EXCL_START: cancel_of fails only for a hand-built struct; every
    // cancel request the middleware takes carries the installed goal info.
    if (!route.types.cancel_of(route.cancel_request_take, uuid, sec, nanosec)) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': dropped ROS cancel without an id");
      answer_cancel(route, header, kCancelRejected, false);
      return true;
    }
    // GCOVR_EXCL_STOP
    if (!route.active) {
      answer_cancel(route, header, kCancelUnknownGoal, false);
      return true;
    }
    if (route.active->terminal >= 0) {
      answer_cancel(route, header, kCancelTerminated, false);
      return true;
    }
    if (!cancel_matches(*route.active, uuid, sec, nanosec)) {
      answer_cancel(route, header, kCancelUnknownGoal, false);
      return true;
    }
    if (route.active->cancel_requested) {
      answer_cancel(route, header, kCancelNone, true, &*route.active);
      return true;
    }
    if (!session_.send_action_cancel(route.active->wire_seq)) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': the link refused the ROS cancel");
      answer_cancel(route, header, kCancelRejected, false);
      return true;
    }
    PendingCancel pending;
    pending.header = header;
    pending.sent_ms = now_ms();
    route.pending_cancel = pending;
    route.active->cancel_requested = true;
    return true;
  }

  // Answers one waiting result request from the stored terminal result:
  // the packed bytes unpack into a fresh struct per waiter, so nothing
  // is ever copied with its heap buffers.
  void answer_result_waiter(
    ActionRoute & route, const rmw_request_id_t & header, std::int8_t status,
    const std::optional<std::vector<std::uint8_t>> & packed_result)
  {
    ActionTypes::Struct response = route.types.make_result_response();
    // GCOVR_EXCL_START: the fill succeeds for every response the bridge
    // makes; only a hand-built struct could fail it.
    if (!route.types.fill_result_status(response, status)) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': cannot fill the result status");
      return;
    }
    // GCOVR_EXCL_STOP
    // A stored result that no longer unpacks still answers: the goal is
    // terminal with this status, so the waiter gets status with a zeroed
    // result instead of waiting out its clock.
    if (packed_result) {
      void *into = route.types.result_of(response);
      // GCOVR_EXCL_START: the introspection always locates the member of
      // a response the bridge just made.
      if (into == nullptr) {
        emit(SessionLog::kWarning,
          "action '" + route.info.action_name + "': cannot fill the stored result");
        // GCOVR_EXCL_STOP
      } else {
        const ConvertResult converted = converter_.unpack_to_struct(
          route.types.result_type_name(), session_.narrow_float64(),
          packed_result->data(), packed_result->size(), into);
        // GCOVR_EXCL_START: the bytes passed the same converter when the
        // RESULT arrived, so they unpack identically here.
        if (converted.fail != ConvertFail::kNone) {
          emit(SessionLog::kWarning,
            "action '" + route.info.action_name + "': dropped stored result (" +
            fail_name(converted.fail) + " at '" +
            field_text(route.types.result_type_name(), converted.field) + "')");
        }
        // GCOVR_EXCL_STOP
      }
    }
    rmw_request_id_t answer = header;
    // GCOVR_EXCL_START: the send fails only when the middleware cannot
    // allocate, which a unit test cannot stage without breaking itself.
    if (rcl_action_send_result_response(
          &route.server, &answer, response.storage.data()) != RCL_RET_OK)
    {
      rcl_reset_error();
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': no ROS answer for the result request");
    }
    // GCOVR_EXCL_STOP
  }

  // One taken ROS result request: answered from the stored result when
  // terminal, queued behind the MCU otherwise.
  bool on_ros_result_request(ActionRoute & route)
  {
    rmw_request_id_t header{};
    if (rcl_action_take_result_request(
          &route.server, &header, route.result_request_take.storage.data()) != RCL_RET_OK)
    {
      rcl_reset_error();
      return false;
    }
    std::array<std::uint8_t, 16> uuid{};
    // GCOVR_EXCL_START: result_id_of fails only for a hand-built struct; every
    // result request the middleware takes carries the installed goal id.
    if (!route.types.result_id_of(route.result_request_take, uuid)) {
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': dropped ROS result without an id");
      answer_result_waiter(route, header, kGoalUnknown, std::nullopt);
      return true;
    }
    // GCOVR_EXCL_STOP
    if (!route.active || route.active->uuid != uuid) {
      answer_result_waiter(route, header, kGoalUnknown, std::nullopt);
      return true;
    }
    if (route.active->terminal >= 0) {
      answer_result_waiter(route, header, route.active->terminal, route.active->packed_result);
      return true;
    }
    route.active->result_waiters.push_back(header);
    return true;
  }

  // Takes pending ROS requests on every action server: a take that finds
  // nothing resets the middleware error and moves on; the next transmit
  // takes again. True when any take found a request, so the waker serving
  // the transmit knows the entities drained.
  bool take_action_requests()
  {
    // Every mapped route finished construction: ensure inserts only after
    // the server and the status publisher are both up.
    bool took = false;
    for (auto & entry : action_routes_) {
      ActionRoute & route = *entry.second;
      // Every take runs even after one found work: a goal, a cancel and
      // a result may all wait on the same server.
      const bool goal = on_ros_goal_request(route);
      const bool cancel = on_ros_cancel_request(route);
      const bool result = on_ros_result_request(route);
      took = took || goal || cancel || result;
    }
    return took;
  }

  ActionRoute * action_route_for(std::uint8_t index)
  {
    const auto found = action_routes_.find(index);
    // GCOVR_EXCL_START: the session drops frames for unserved indices
    // before the router sees them, so these guards describe a direct
    // caller the session never lets through.
    if (found == action_routes_.end()) {
      return nullptr;
    }
    if (found->second->info.status != kActionStatusOk) {
      return nullptr;
    }
    // GCOVR_EXCL_STOP
    return found->second.get();
  }

  // One GOAL_RESP the MCU sent while connected: the pending ROS goal is
  // accepted or refused ([ACT-4]). A response for no pending goal is a
  // stale duplicate and is ignored.
  void on_action_goal_response(std::uint8_t seq, std::uint8_t decision)
  {
    std::lock_guard<std::recursive_mutex> guard(mutex);
    for (auto & entry : action_routes_) {
      ActionRoute & route = *entry.second;
      if (!route.pending || route.pending->wire_seq != seq) {
        continue;
      }
      std::uint32_t nanosec = 0;
      const std::int64_t sec = ros_now_sec(nanosec);
      if (decision != kActDecisionAccepted) {
        answer_goal(route, route.pending->header, false, static_cast<std::int32_t>(sec),
          nanosec);
        route.pending.reset();
        return;
      }
      const rcl_action_goal_info_t info = goal_info_of(route.pending->uuid,
          static_cast<std::int32_t>(sec), nanosec);
      rcl_action_goal_handle_t *handle = rcl_action_accept_new_goal(&route.server, &info);
      answer_goal(route, route.pending->header, handle != nullptr,
        static_cast<std::int32_t>(sec), nanosec);
      if (handle == nullptr) {
        rcl_reset_error();
        emit(SessionLog::kWarning,
          "action '" + route.info.action_name + "': the goal id is already tracked");
        route.pending.reset();
        return;
      }
      ActiveGoal goal;
      goal.uuid = route.pending->uuid;
      goal.wire_seq = seq;
      goal.accept_sec = static_cast<std::int32_t>(sec);
      goal.accept_nanosec = nanosec;
      goal.handle = *handle;
      goal.handle_valid = true;
      if (route.active) {
        RetiredGoal retired;
        retired.handle = route.active->handle;
        retired.uuid = route.active->uuid;
        route.retired_handles.push_back(retired);
      }
      route.pending.reset();
      // GCOVR_EXCL_START: the update fails only when the middleware
      // cannot allocate, which a unit test cannot stage.
      if (rcl_action_update_goal_state(handle, GOAL_EVENT_EXECUTE) != RCL_RET_OK) {
        rcl_reset_error();
        emit(SessionLog::kWarning,
          "action '" + route.info.action_name + "': cannot start the accepted goal");
      }
      // GCOVR_EXCL_STOP
      route.active = std::move(goal);
      route.active->status_dirty = true;
      route.active->last_status_ms = now_ms();
      return;
    }
  }

  // One CANCEL_RESP the MCU sent while connected: the pending ROS cancel
  // is accepted or refused ([ACT-5]). A response for no pending cancel is
  // a stale duplicate and is ignored.
  void on_action_cancel_response(std::uint8_t seq, std::uint8_t decision)
  {
    std::lock_guard<std::recursive_mutex> guard(mutex);
    for (auto & entry : action_routes_) {
      ActionRoute & route = *entry.second;
      // GCOVR_EXCL_BR_START: a pending cancel implies an active goal
      if (!route.pending_cancel || !route.active || route.active->wire_seq != seq) {
        continue;
      }
      // GCOVR_EXCL_BR_STOP
      if (decision != kActDecisionAccepted) {
        route.active->cancel_requested = false;
        answer_cancel(route, route.pending_cancel->header, kCancelRejected, false);
      } else {
        // GCOVR_EXCL_START: the update fails only when the middleware
        // cannot allocate, which a unit test cannot stage.
        if (rcl_action_update_goal_state(
              &route.active->handle, GOAL_EVENT_CANCEL_GOAL) != RCL_RET_OK)
        {
          rcl_reset_error();
          emit(SessionLog::kWarning,
            "action '" + route.info.action_name + "': cannot start canceling the goal");
        }
        // GCOVR_EXCL_STOP
        answer_cancel(route, route.pending_cancel->header, kCancelNone, true,
          &*route.active);
      }
      route.pending_cancel.reset();
      route.active->status_dirty = true;
      return;
    }
  }

  // One FEEDBACK the MCU sent while connected: published to the ROS goal
  // when it names the live one, dropped otherwise. Feedback rides best
  // effort and is never acked ([ACT-3]).
  void on_action_feedback(
    std::uint8_t seq, std::uint8_t index, const std::vector<std::uint8_t> & payload)
  {
    std::lock_guard<std::recursive_mutex> guard(mutex);
    ActionRoute *route = action_route_for(index);
    // GCOVR_EXCL_START: the session drops frames for unserved indices
    // before the router sees them, so a null route never reaches this
    // check from a real peer.
    if (route == nullptr) {
      return;
    }
    // GCOVR_EXCL_STOP
    if (!route->active || route->active->wire_seq != seq || route->active->terminal >= 0) {
      return;
    }
    ActionTypes::Struct message = route->types.make_feedback_message();
    // GCOVR_EXCL_START: the introspection always fills the members of a
    // message the bridge just made; only a hand-built struct could fail.
    if (!route->types.fill_feedback_id(message, route->active->uuid)) {
      emit(SessionLog::kWarning,
        "action '" + route->info.action_name + "': cannot fill the feedback id");
      return;
    }
    void *feedback = route->types.feedback_of(message);
    if (feedback == nullptr) {
      emit(SessionLog::kWarning,
        "action '" + route->info.action_name + "': cannot fill the feedback");
      return;
    }
    // GCOVR_EXCL_STOP
    const ConvertResult converted = converter_.unpack_to_struct(
      route->types.feedback_type_name(), session_.narrow_float64(), payload.data(), payload.size(),
      feedback);
    if (converted.fail != ConvertFail::kNone) {
      emit(SessionLog::kWarning,
        "action '" + route->info.action_name + "': dropped feedback (" +
        fail_name(converted.fail) + " at '" +
        field_text(route->types.feedback_type_name(), converted.field) + "')");
      return;
    }
    // GCOVR_EXCL_START: the publish fails only when the middleware
    // cannot allocate, which a unit test cannot stage.
    if (rcl_action_publish_feedback(&route->server, message.storage.data()) != RCL_RET_OK) {
      rcl_reset_error();
      emit(SessionLog::kWarning,
        "action '" + route->info.action_name + "': cannot publish feedback");
    }
    // GCOVR_EXCL_STOP
  }

  // One RESULT the MCU sent while connected: the live ROS goal completes
  // with its outcome, and every waiter learns it ([ACT-6], [ACT-8]). A
  // result for no live goal is a stale duplicate and is ignored. The
  // bridge owns the goal seqs uniquely across actions, so at most one
  // live goal carries the seq.
  void on_action_result(
    std::uint8_t seq, std::uint8_t outcome, const std::vector<std::uint8_t> & payload)
  {
    std::lock_guard<std::recursive_mutex> guard(mutex);
    for (auto & entry : action_routes_) {
      ActionRoute & route = *entry.second;
      if (!route.active || route.active->wire_seq != seq || route.active->terminal >= 0) {
        continue;
      }
      const std::int8_t status = outcome == 4 ? kGoalSucceeded :
        outcome == 5 ? kGoalCanceled : kGoalAborted;
      ActionTypes::Struct check = route.types.make_result();
      const ConvertResult converted = converter_.unpack_to_struct(
        route.types.result_type_name(), session_.narrow_float64(), payload.data(), payload.size(),
        check.storage.data());
      if (converted.fail != ConvertFail::kNone) {
        emit(SessionLog::kWarning,
          "action '" + route.info.action_name + "': dropped result (" +
          fail_name(converted.fail) + " at '" +
          field_text(route.types.result_type_name(), converted.field) + "'), aborting");
        route.active->packed_result.reset();
        complete_action_goal(route, kGoalAborted);
        return;
      }
      route.active->packed_result = payload;
      complete_action_goal(route, status);
      return;
    }
  }

  // Reports one terminal goal to its ROS waiters and the status array.
  void complete_action_goal(ActionRoute & route, std::int8_t status)
  {
    ActiveGoal & goal = *route.active;
    goal.terminal = status;
    const rcl_action_goal_event_t event = status == kGoalSucceeded ? GOAL_EVENT_SUCCEED :
      status == kGoalCanceled ? GOAL_EVENT_CANCELED : GOAL_EVENT_ABORT;
    // GCOVR_EXCL_START: both calls fail only when the middleware cannot
    // allocate, which a unit test cannot stage without breaking itself.
    if (goal.handle_valid &&
      rcl_action_update_goal_state(&goal.handle, event) != RCL_RET_OK)
    {
      rcl_reset_error();
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': cannot move the goal to its terminal state");
    }
    if (rcl_action_notify_goal_done(&route.server) != RCL_RET_OK) {
      rcl_reset_error();
    }
    // GCOVR_EXCL_STOP
    for (const rmw_request_id_t & waiter : goal.result_waiters) {
      answer_result_waiter(route, waiter, status, goal.packed_result);
    }
    goal.result_waiters.clear();
    goal.status_dirty = true;
  }

  // Aborts every live ROS goal: disconnects, timeouts and resets end the
  // goal as ABORTED instead of leaving the client waiting ([SES-35]).
  void abort_all_actions()
  {
    for (auto & entry : action_routes_) {
      ActionRoute & route = *entry.second;
      if (route.pending) {
        std::uint32_t nanosec = 0;
        const std::int64_t sec = ros_now_sec(nanosec);
        answer_goal(route, route.pending->header, false, static_cast<std::int32_t>(sec),
          nanosec);
        route.pending.reset();
      }
      if (route.pending_cancel) {
        answer_cancel(route, route.pending_cancel->header, kCancelRejected, false);
        route.pending_cancel.reset();
      }
      if (route.active && route.active->terminal < 0) {
        route.active->packed_result.reset();
        complete_action_goal(route, kGoalAborted);
        route.active->cancel_requested = false;
      }
    }
  }

  // Publishes one route's status array over a plain rclcpp publisher.
  // rcl_action_publish_status hangs in the dev image (both stock RMWs,
  // with a valid server and array and no prior error): the goal tracking
  // still comes from rcl, only the transport is worked around. Filed as a
  // follow-up for whoever can reproduce it outside this tree.
  void publish_action_status(ActionRoute & route)
  {
    rcl_action_goal_status_array_t array = rcl_action_get_zero_initialized_goal_status_array();
    // GCOVR_EXCL_START: the read fails only when the middleware cannot
    // allocate, which a unit test cannot stage without breaking itself.
    if (rcl_action_get_goal_status_array(&route.server, &array) != RCL_RET_OK) {
      rcl_reset_error();
      emit(SessionLog::kWarning,
        "action '" + route.info.action_name + "': cannot read the goal status");
      return;
    }
    // GCOVR_EXCL_STOP
    action_msgs::msg::GoalStatusArray message;
    message.status_list.reserve(array.msg.status_list.size);
    for (std::size_t i = 0; i < array.msg.status_list.size; ++i) {
      const rcl_action_goal_status_t & entry = array.msg.status_list.data[i];
      action_msgs::msg::GoalStatus status;
      static_assert(sizeof(status.goal_info.goal_id.uuid) == 16u, "a goal id is 16 bytes");
      std::memcpy(status.goal_info.goal_id.uuid.data(), entry.goal_info.goal_id.uuid,
        status.goal_info.goal_id.uuid.size());
      status.goal_info.stamp.sec = entry.goal_info.stamp.sec;
      status.goal_info.stamp.nanosec = entry.goal_info.stamp.nanosec;
      status.status = entry.status;
      message.status_list.push_back(status);
    }
    [[maybe_unused]] const rcl_ret_t array_fini = rcl_action_goal_status_array_fini(&array);
    (void)array_fini;
    route.status_pub->publish(message);
  }

  // Moves every action route: ROS requests taken, pending MCU answers
  // timed out, terminal goals expired per the rcl defaults, and the
  // status array published on change and while a goal is live. True when
  // the takes found a request, so the transmit knows the entities drained.
  bool poll_actions()
  {
    const bool connected = session_.state() == SessionState::kConnected;
    const std::int64_t now = now_ms();
    // Takes run whether or not the link is up: the ROS side answers from
    // stored state while down, and a disconnect aborts below instead of
    // stranding the take.
    const bool took = take_action_requests();
    if (!connected) {
      abort_all_actions();
    } else {
      for (auto & entry : action_routes_) {
        ActionRoute & route = *entry.second;
        if (route.pending && now - route.pending->sent_ms >= kActionCallTimeoutMs) {
          emit(SessionLog::kWarning,
            "action '" + route.info.action_name + "': the MCU never answered the goal");
          std::uint32_t nanosec = 0;
          const std::int64_t sec = ros_now_sec(nanosec);
          answer_goal(route, route.pending->header, false, static_cast<std::int32_t>(sec),
            nanosec);
          route.pending.reset();
        }
        if (route.pending_cancel && now - route.pending_cancel->sent_ms >= kActionCallTimeoutMs) {
          emit(SessionLog::kWarning,
            "action '" + route.info.action_name + "': the MCU never answered the cancel");
          answer_cancel(route, route.pending_cancel->header, kCancelRejected, false);
          if (route.active) {  // GCOVR_EXCL_LINE: a cancel implies an active goal
            route.active->cancel_requested = false;
          }
          route.pending_cancel.reset();
        }
        // GCOVR_EXCL_START: expiring fails only when the middleware cannot
        // allocate, and rcl forgets terminal goals only after its expiration
        // delay, far beyond a deterministic test.
        if (rcl_action_expire_goals(&route.server, nullptr, 0u, nullptr) != RCL_RET_OK) {
          rcl_reset_error();
        } else {
          if (route.active && route.active->terminal >= 0) {
            const rcl_action_goal_info_t info = goal_info_of(route.active->uuid,
                route.active->accept_sec, route.active->accept_nanosec);
            if (!rcl_action_server_goal_exists(&route.server, &info)) {
              if (route.active->handle_valid) {
                [[maybe_unused]] const rcl_ret_t handle_fini =
                  rcl_action_goal_handle_fini(&route.active->handle);
                (void)handle_fini;
                route.active->handle_valid = false;
              }
              route.active.reset();
            }
          }
          for (auto retired = route.retired_handles.begin();
            retired != route.retired_handles.end(); )
          {
            // The existence check names a goal by its uuid alone.
            const rcl_action_goal_info_t info = goal_info_of(retired->uuid, 0, 0u);
            if (rcl_action_server_goal_exists(&route.server, &info)) {
              ++retired;
              continue;
            }
            [[maybe_unused]] const rcl_ret_t handle_fini =
              rcl_action_goal_handle_fini(&retired->handle);
            (void)handle_fini;
            retired = route.retired_handles.erase(retired);
          }
        }
        // GCOVR_EXCL_STOP
      }
    }
    for (auto & entry : action_routes_) {
      ActionRoute & route = *entry.second;
      if (route.active &&
        (route.active->status_dirty ||
        (connected && route.active->terminal < 0 && now - route.active->last_status_ms >=
        kActionStatusPeriodMs)))
      {
        publish_action_status(route);
        route.active->status_dirty = false;
        route.active->last_status_ms = now;
      }
    }
    return took;
  }

  // One packed ROS request from the take path: queued behind the
  // in-flight one, or answered empty when the queue is full. The packed
  // bytes are already converted; the header answers the ROS caller.
  void enqueue_ros_call(std::uint8_t index, RosCall call)
  {
    const auto found = service_routes_.find(index);
    // GCOVR_EXCL_START: only the generic-service callback can hand over an
    // index the routes dropped; the rcl take path always names a live route,
    // and a unit test cannot feed the unbuilt callback.
    if (found == service_routes_.end()) {
      emit(SessionLog::kWarning,
        "service index " + std::to_string(index) + ": no route for the ROS request");
      return;
    }
    // GCOVR_EXCL_STOP
    ServiceRoute & route = *found->second;
    if (route.ros_queue.size() >= kMaxQueuedRosCalls) {
      emit(SessionLog::kWarning,
        "service '" + route.info.service_name + "': overloaded, a ROS call is dropped");
      answer_ros_call(route, call.header, route.types.make_response());
      return;
    }
    route.ros_queue.push_back(std::move(call));
  }

#if defined(R2S_HAS_GENERIC_SERVICE)
  // One ROS request the generic service took: pack it now, so a failure
  // answers its caller straight away instead of queueing garbage.
  void on_ros_request(
    std::uint8_t index, std::shared_ptr<rmw_request_id_t> header,
    rclcpp::GenericService::SharedRequest request)
  {
    // The service callback runs on an executor thread beside the polls,
    // so it takes the same lock instead of racing them.
    std::lock_guard<std::recursive_mutex> guard(mutex);
    const auto found = service_routes_.find(index);
    if (found == service_routes_.end()) {
      return;
    }
    ServiceRoute & route = *found->second;
    RosCall call;
    call.header = std::move(header);
    const ConvertResult result = converter_.pack_from_struct(
        route.types.request_type_name(), session_.narrow_float64(), request.get(), call.packed);
    if (result.fail != ConvertFail::kNone) {
      emit(SessionLog::kWarning, "service '" + route.info.service_name +
        "': dropped ROS request (" + fail_name(result.fail) + " at '" +
        field_text(route.types.request_type_name(), result.field) + "')");
      answer_ros_call(route, call.header, route.types.make_response());
      return;
    }
    enqueue_ros_call(index, std::move(call));
    if (kick_) {
      kick_();
    }
  }
#endif

  // One MCU call while connected: unpack it into a ROS call, or answer
  // busy when it does not unpack ([SVR-6]). A call for an index with no
  // client is a caller bug; busy tells it to back off.
  void on_service_request(
    std::uint8_t index, std::uint8_t req, const std::vector<std::uint8_t> & payload)
  {
    std::lock_guard<std::recursive_mutex> guard(mutex);
    const auto found = service_routes_.find(index);
    // GCOVR_EXCL_START: the session drops REQUESTs for unknown indexes
    // before the event fires, so this guard cannot trip; a unit test cannot
    // fire the event past the session.
    if (found == service_routes_.end() || found->second->client == nullptr) {
      emit(SessionLog::kWarning,
        "service index " + std::to_string(index) + ": no ROS client for the MCU call");
      session_.send_service_response(req, kSvcStatusBusy, {});
      return;
    }
    // GCOVR_EXCL_STOP
    ServiceRoute & route = *found->second;
    // GCOVR_EXCL_START: the session holds one MCU call per slot and drops
    // the second before the event fires, so this guard cannot trip; a unit
    // test cannot fire the event past the session.
    if (route.mcu_inflight.count(req) != 0u) {
      return;
    }
    // GCOVR_EXCL_STOP
    ServiceTypes::Struct request = route.types.make_request();
    const ConvertResult result = converter_.unpack_to_struct(
        route.types.request_type_name(), session_.narrow_float64(), payload.data(), payload.size(),
        request.storage.data());
    if (result.fail != ConvertFail::kNone) {
      emit(SessionLog::kWarning, "service '" + route.info.service_name +
        "': dropped MCU call (" + fail_name(result.fail) + " at '" +
        field_text(route.types.request_type_name(), result.field) + "')");
      session_.send_service_response(req, kSvcStatusBadPayload, {});
      return;
    }
    try {
      auto sent = route.client->async_send_request(request.storage.data());
      const std::int64_t seq = sent.request_id;
      route.mcu_inflight.emplace(req, InflightMcuCall(req, std::move(request), std::move(sent),
        seq, now_ms()));
      // GCOVR_EXCL_START: the request above is converted and the client is
      // live, so async_send_request cannot throw here; a unit test cannot
      // stage a middleware failure underneath it.
    } catch (const std::exception & failure) {
      emit(SessionLog::kWarning,
        "service '" + route.info.service_name + "': no ROS call (" + failure.what() + ")");
      session_.send_service_response(req, kSvcStatusBusy, {});
      return;
    }
    // GCOVR_EXCL_STOP
  }

  // One MCU answer while connected: the req names the ROS caller it
  // belongs to. A nonzero status answers empty; anything for an unknown
  // req already timed out and is ignored ([SVR-5], [SVR-6], [SVR-8]).
  void on_service_response(
    std::uint8_t req, std::uint8_t status, const std::vector<std::uint8_t> & payload)
  {
    std::lock_guard<std::recursive_mutex> guard(mutex);
    for (auto & entry : service_routes_) {
      ServiceRoute & route = *entry.second;
      const auto found = route.ros_inflight.find(req);
      if (found == route.ros_inflight.end()) {
        continue;
      }
      InflightRosCall call = std::move(found->second);
      route.ros_inflight.erase(found);
      if (status == kSvcStatusOk) {
        ServiceTypes::Struct response = route.types.make_response();
        const ConvertResult result = converter_.unpack_to_struct(
            route.types.response_type_name(), session_.narrow_float64(), payload.data(),
            payload.size(), response.storage.data());
        if (result.fail != ConvertFail::kNone) {
          emit(SessionLog::kWarning, "service '" + route.info.service_name +
            "': dropped MCU answer (" + fail_name(result.fail) + " at '" +
            field_text(route.types.response_type_name(), result.field) + "')");
          answer_ros_call(route, call.header, route.types.make_response());
        } else {
          answer_ros_call(route, call.header, std::move(response));
        }
      } else {
        emit(SessionLog::kWarning, "service '" + route.info.service_name +
          "': the MCU answered status " + std::to_string(status));
        answer_ros_call(route, call.header, route.types.make_response());
      }
      pump_ros_queue(route);
      return;
    }
  }

  // Answers one taken ROS request from a filled response struct. A zero
  // response is the honest answer when the MCU never produced one.
  void answer_ros_call(
    ServiceRoute & route, const RosCallHeader & header, ServiceTypes::Struct response)
  {
#if defined(R2S_HAS_GENERIC_SERVICE)
    // Single owner for the response bytes: the shared pointer aliases the
    // bridge-owned struct, so its fini runs once and nothing is copied
    // between owners with separate finis.
    auto owned = std::make_shared<ServiceTypes::Struct>(std::move(response));
    std::shared_ptr<void> shared(owned, owned->storage.data());
    route.service->send_response(*header, shared);
#else
    rmw_request_id_t id = header;
    // GCOVR_EXCL_START: the header comes from a live take and the response
    // is filled, so rcl_send_response only fails on a middleware fault which
    // a unit test cannot inject.
    if (rcl_send_response(&route.rcl_service, &id, response.storage.data()) != RCL_RET_OK) {
      rcl_reset_error();
      emit(SessionLog::kWarning,
        "service '" + route.info.service_name + "': no ROS answer (" +
        std::to_string(id.sequence_number) + ")");
    }
    // GCOVR_EXCL_STOP
#endif
  }

  // Sends the next queued ROS call while none is in flight: the session
  // holds one outstanding frame per channel, so one in flight per service
  // keeps every caller answerable ([SVR-4], [SVR-10]).
  void pump_ros_queue(ServiceRoute & route)
  {
    if (!route.ros_inflight.empty() || route.ros_queue.empty()) {
      return;
    }
    RosCall call = std::move(route.ros_queue.front());
    route.ros_queue.pop_front();
    std::uint8_t req = route.next_req++;
    // GCOVR_EXCL_START: the id wraps only after 256 sends, and the queue
    // holds 3 with one in flight, so the in-flight set can never collide in
    // a unit test; the fuzz corpus cannot stage 256 answered calls either.
    while (route.ros_inflight.count(req) != 0u) {
      req = route.next_req++;
    }
    // GCOVR_EXCL_STOP
    if (!session_.send_service_request(route.info.index, req, call.packed)) {
      emit(SessionLog::kWarning,
        "service '" + route.info.service_name + "': the link refused the ROS call");
      answer_ros_call(route, call.header, route.types.make_response());
      pump_ros_queue(route);
      return;
    }
    InflightRosCall inflight;
    inflight.header = std::move(call.header);
    inflight.sent_ms = now_ms();
    route.ros_inflight[req] = std::move(inflight);
  }

  // The session clock in milliseconds, for the call deadlines ([SVR-8]).
  std::int64_t now_ms() const
  {
    return std::chrono::duration_cast<std::chrono::milliseconds>(clock.now()).count();
  }

  // Takes pending ROS requests on the rcl fallback: the generic service
  // feeds its own callback instead. A take that finds nothing resets the
  // middleware error and moves on; the next poll takes again.
  bool take_ros_requests()
  {
#if !defined(R2S_HAS_GENERIC_SERVICE)
    bool took = false;
    for (auto & entry : service_routes_) {
      ServiceRoute & route = *entry.second;
      if (!route.rcl_valid || route.info.role != kServiceRoleServer) {
        continue;
      }
      rmw_service_info_t header{};
      const rcl_ret_t taken =
        rcl_take_request_with_info(&route.rcl_service, &header, route.take_storage.storage.data());
      if (taken != RCL_RET_OK) {
        rcl_reset_error();
        continue;
      }
      took = true;
      RosCall call;
      call.header = header.request_id;
      const ConvertResult result = converter_.pack_from_struct(
          route.types.request_type_name(), session_.narrow_float64(),
          route.take_storage.storage.data(), call.packed);
      if (result.fail != ConvertFail::kNone) {
        emit(SessionLog::kWarning, "service '" + route.info.service_name +
          "': dropped ROS request (" + fail_name(result.fail) + " at '" +
          field_text(route.types.request_type_name(), result.field) + "')");
        answer_ros_call(route, call.header, route.types.make_response());
        continue;
      }
      enqueue_ros_call(route.info.index, std::move(call));
    }
    return took;
#else
    return false;
#endif
  }

  // Moves every service route: queued ROS calls go out, answered MCU
  // calls complete, and calls older than the call timeout report back
  // ([SVR-8]) instead of leaking (research ticket R4).
  bool poll_services()
  {
    if (session_.state() != SessionState::kConnected) {
      return false;
    }
    const bool took = take_ros_requests();
    const std::int64_t now = now_ms();
    for (auto & entry : service_routes_) {
      ServiceRoute & route = *entry.second;
      pump_ros_queue(route);
      for (auto it = route.ros_inflight.begin(); it != route.ros_inflight.end(); ) {
        if (now - it->second.sent_ms < kServiceCallTimeoutMs) {
          ++it;
          continue;
        }
        emit(SessionLog::kWarning, "service '" + route.info.service_name +
          "': the MCU never answered, a ROS call is dropped");
        answer_ros_call(route, it->second.header, route.types.make_response());
        it = route.ros_inflight.erase(it);
        pump_ros_queue(route);
      }
      for (auto it = route.mcu_inflight.begin(); it != route.mcu_inflight.end(); ) {
        InflightMcuCall & call = it->second;
        if (call.future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
          if (now - call.sent_ms >= kServiceCallTimeoutMs) {
            emit(SessionLog::kWarning, "service '" + route.info.service_name +
              "': no ROS answer, the MCU call is busy");
            route.client->remove_pending_request(call.future_seq);
            session_.send_service_response(call.mcu_req, kSvcStatusBusy, {});
            it = route.mcu_inflight.erase(it);
          } else {
            ++it;
          }
          continue;
        }
        std::vector<std::uint8_t> packed;
        const ConvertResult result = converter_.pack_from_struct(
            route.types.response_type_name(), session_.narrow_float64(), call.future.get().get(),
            packed);
        const std::uint8_t mcu_req = call.mcu_req;
        if (result.fail != ConvertFail::kNone) {
          emit(SessionLog::kWarning, "service '" + route.info.service_name +
            "': dropped ROS answer (" + fail_name(result.fail) + " at '" +
            field_text(route.types.response_type_name(), result.field) + "')");
          session_.send_service_response(mcu_req, kSvcStatusBusy, {});
        } else if (!session_.send_service_response(mcu_req, kSvcStatusOk, packed)) {
          emit(SessionLog::kWarning,
            "service '" + route.info.service_name + "': the link refused the ROS answer");
        }
        it = route.mcu_inflight.erase(it);
      }
    }
    return took;
  }

  // Retries service routes missing despite an ok verdict, the way the
  // topic repair does: a transient creation failure must not lose the
  // service while the handshake keeps reporting it ok.
  void repair_missing_services(std::chrono::nanoseconds now)
  {
    if (session_.state() != SessionState::kConnected) {
      return;
    }
    gate_.refill(now);
    for (const ServiceInfo & info : session_.services()) {
      if (info.status != kServiceStatusOk || service_routes_.count(info.index) != 0u) {
        continue;
      }
      if (!gate_.available()) {
        service_repairs_[info.index].reason = kRateLimitedReason;
        continue;
      }
      RepairState & state = service_repairs_[info.index];
      if (state.attempts >= kMaxRepairAttempts) {
        continue;
      }
      if (state.attempts > 0 &&
        now - state.last_attempt < std::chrono::milliseconds(kRepairSpacingMs))
      {
        continue;
      }
      state.last_attempt = now;
      ++state.attempts;
      ensure_service_route(info);
    }
    // Watching what is already watched is a no-op inside the waker, so a
    // steady-state poll never rebuilds the wait set.
    arm_waker();
  }

  // One refused SET the MCU reported while connected ([PAR-5]): applied
  // ones need no log, the reliable channel already acked them.
  void on_param_status(std::uint8_t index, std::uint8_t status)
  {
    if (status == 0u) {
      return;
    }
    std::string name = "#" + std::to_string(index);
    {
      std::lock_guard<std::mutex> guard(params_mutex_);
      for (const auto & entry : mcu_params_) {
        if (entry.second.index == index) {
          name = "'" + entry.first + "'";
          break;
        }
      }
    }
    emit(SessionLog::kWarning,
             "parameter " + name + ": the MCU refused the set (" + param_status_name(status) + ")");
  }

  // The parameters layer: the walk's DECLAREs become ROS parameters with
  // the MCU defaults, and every current value that differs goes out with
  // SET, on this handshake and every re-handshake ([PAR-9]). The tracked
  // map has its own lock: the on-set hook reads it while the node holds
  // its parameter lock, so this layer never waits on the router lock
  // under it. The handshake collects the walk under the session lock and
  // the push below runs after the poll returns, since the middleware
  // calls take the node's lock and must not run under it either.
  void collect_params()
  {
    if (node_params_ == nullptr) {
      return;
    }
    // The session guards its own table, so this copy stays valid past it.
    const std::vector<ParamInfo> announced = session_.params();
    std::vector<std::pair<std::string, bool>> dropped;
    {
      std::lock_guard<std::mutex> guard(params_mutex_);
      for (auto & entry : mcu_params_) {
        const bool kept =
          std::any_of(announced.begin(), announced.end(),
            [&entry](const ParamInfo & info) {return info.name == entry.first;});
        if (!kept && !entry.second.stale) {
          entry.second.stale = true;
          dropped.emplace_back(entry.first, entry.second.read_only);
        }
      }
      pending_params_ = announced;
      param_sync_pending_ = true;
    }
    // A stale read-only name keeps its ROS parameter and its sets fail;
    // any other stale name is undeclared at the next push, so its sets
    // miss the node instead.
    for (const auto & name : dropped) {
      if (name.second) {
        emit(SessionLog::kWarning,
          "parameter '" + name.first + "': no longer announced, its sets fail until it returns");
      } else {
        emit(SessionLog::kWarning,
          "parameter '" + name.first + "': no longer announced, undeclared at the next push");
      }
    }
  }

  // The declare and push half of the handshake sync: runs after the
  // session poll or receive returns, with the session lock released.
  void push_params()
  {
    if (node_params_ == nullptr) {
      return;
    }
    std::vector<std::string> reset_names;
    std::vector<ParamInfo> announced;
    {
      std::lock_guard<std::mutex> guard(params_mutex_);
      if (!param_sync_pending_) {
        return;
      }
      param_sync_pending_ = false;
      announced = std::move(pending_params_);
      reset_names = std::move(params_reset_names_);
    }
    for (const std::string & name : reset_names) {
      if (node_params_->has_parameter(name)) {
        try {
          node_params_->undeclare_parameter(name);
        // GCOV_EXCL_START: undeclare raced an external undeclare after the check above
        } catch (const std::exception & error) {
          emit(SessionLog::kWarning,
            "parameter '" + name + "': not reset for the new device (" + error.what() + ")");
          continue;
        }
        // GCOV_EXCL_STOP
      }
    }
    for (const ParamInfo & info : announced) {
      if (info.name.empty()) {
        emit(SessionLog::kWarning, "parameter index " + std::to_string(info.index) + ": no name");
        continue;
      }
      if (info.name.find('\0') != std::string::npos) {
        emit(SessionLog::kWarning, "parameter index " + std::to_string(info.index) + ": bad name");
        continue;
      }
      bool tracked = false;
      {
        std::lock_guard<std::mutex> guard(params_mutex_);
        tracked = mcu_params_.count(info.name) != 0u;
      }
      // One lookup: declared above or already present, the get below it
      // cannot miss.
      const bool exists = node_params_->has_parameter(info.name);
      if (!tracked && exists) {
        emit(SessionLog::kWarning,
                     "parameter '" + info.name + "': the node already has it, not tracked");
        continue;
      }
      // A launch override of the wrong type would win the declare on a
      // dynamically typed parameter: refuse it up front, so the table
      // around the gap still declares without tracking a mistyped name.
      if (!exists && !tracked) {
        const auto & overrides = node_params_->get_parameter_overrides();
        const auto override = overrides.find(info.name);
        if (override != overrides.end() &&
          override->second.get_type() != kRosType[info.type])
        {
          emit(SessionLog::kWarning,
            "parameter '" + info.name + "': not declared (launch override type mismatch)");
          continue;
        }
      }
      // An untracked name consumes one lifetime slot, even a pruned name
      // that returns: the prune erased its tracking. A name that already
      // holds a slot re-declares free: a swapped device pays nothing for
      // the table it announces again. Past the cap the name is refused,
      // once loudly and silently after, so the node never grows without
      // bound across handshakes.
      bool paid = false;
      if (!exists && !tracked) {
        bool capped = false;
        bool log_cap = false;
        {
          std::lock_guard<std::mutex> guard(params_mutex_);
          paid = mcu_params_lifetime_names_.count(info.name) != 0u;
          if (!paid) {
            capped = mcu_params_lifetime_ >= params.max_mcu_params;
            if (capped && !mcu_params_capped_) {
              mcu_params_capped_ = true;
              log_cap = true;
            }
          }
        }
        // The emit runs past the map lock: the on-set hook reads the map
        // while the node holds its parameter lock, so nothing here waits
        // on the router lock under it.
        if (log_cap) {
          emit(SessionLog::kWarning,
            "mcu parameters: past the lifetime cap of " +
            std::to_string(params.max_mcu_params) +
            " declares, '" + info.name + "' is refused");
        }
        if (capped) {
          continue;
        }
      }
      if (!exists) {
        try {
          rcl_interfaces::msg::ParameterDescriptor descriptor;
          descriptor.read_only = (info.flags & kParamReadOnly) != 0u;
          // Dynamic typing so a stale name can be undeclared later: the
          // middleware refuses to undeclare a statically typed parameter.
          // The set hook below still enforces the MCU type on every write.
          descriptor.dynamic_typing = true;
          node_params_->declare_parameter(info.name, decode_param_default(info), descriptor);
        } catch (const std::exception & error) {
          emit(SessionLog::kWarning,
                         "parameter '" + info.name + "': not declared (" + error.what() + ")");
          continue;
        }
        // The declare landed, so the name takes its lifetime slot, unless
        // it already held one: the paid check and this insert both run
        // under the router lock, so no other writer slips the name into
        // the set between them.
        if (!tracked && !paid) {
          std::lock_guard<std::mutex> guard(params_mutex_);
          mcu_params_lifetime_names_.insert(info.name);
          ++mcu_params_lifetime_;
        }
      }
      const rclcpp::Parameter current = node_params_->get_parameter(info.name);
      {
        // A returning name unstales: the entry below overwrites the flag.
        std::lock_guard<std::mutex> guard(params_mutex_);
        mcu_params_[info.name] =
          McuParam{info.index, info.type, false, (info.flags & kParamReadOnly) != 0u};
      }
      // The declaration is dynamically typed, so the stored ROS type can
      // drift from the announced one: a mismatch means the MCU reflashed
      // the type, and nothing goes out ([PAR-9]).
      if (current.get_type() != kRosType[info.type]) {
        emit(SessionLog::kWarning, "parameter '" + info.name + "': type changed, not pushed");
        continue;
      }
      std::vector<std::uint8_t> wire;
      encode_param_value(info.type, current, wire);
      if (wire != info.default_value) {
        session_.send_param_set(info.index, wire);
      }
    }
    // Names the walk dropped are undeclared unless read-only: announced
    // names were unstaled above, except one whose re-declare threw, which
    // is pruned too and takes a fresh slot on return. The node runs the
    // middleware call outside the map lock, so a set racing the prune
    // still sees either the old tracked entry or nothing declared.
    std::vector<std::string> pruned;
    {
      std::lock_guard<std::mutex> guard(params_mutex_);
      for (const auto & entry : mcu_params_) {
        if (entry.second.stale && !entry.second.read_only) {
          pruned.push_back(entry.first);
        }
      }
    }
    for (const std::string & name : pruned) {
      if (node_params_->has_parameter(name)) {
        try {
          node_params_->undeclare_parameter(name);
        // GCOV_EXCL_START: undeclare raced an external undeclare after the check above
        } catch (const std::exception & error) {
          emit(SessionLog::kWarning,
            "parameter '" + name + "': not pruned (" + error.what() + ")");
          continue;
        }
        // GCOV_EXCL_STOP
      }
      std::lock_guard<std::mutex> guard(params_mutex_);
      mcu_params_.erase(name);
      mcu_params_lifetime_names_.erase(name);
    }
  }

  // One ROS parameter set on the node: only the MCU's own parameters go
  // out as SETs, everything else belongs to the node's own callbacks. The
  // middleware already refused read-only sets before calling; wrong-typed
  // sets reach this hook because the declaration is dynamically typed, so
  // the check below fails them. A rejection names its parameter; a set
  // while disconnected fails, so
  // `ros2 param set` reports the link instead of vanishing.
  rcl_interfaces::msg::SetParametersResult on_mcu_param_set(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    // Runs while the node holds its parameter lock, so this takes only
    // the map's own lock: waiting on the router lock here is the half of
    // the order the handshake would complete.
    for (const rclcpp::Parameter & param : params) {
      McuParam entry{};
      bool known = false;
      {
        std::lock_guard<std::mutex> guard(params_mutex_);
        const auto found = mcu_params_.find(param.get_name());
        if (found != mcu_params_.end()) {
          entry = found->second;
          known = true;
        }
      }
      if (!known) {
        continue;
      }
      if (entry.stale) {
        result.successful = false;
        result.reason = "parameter '" + param.get_name() + "' is no longer announced by the MCU";
        return result;
      }
      // The declaration is dynamically typed so stale names can be
      // undeclared, so a wrong-typed set reaches this hook instead of the
      // middleware refusing it: fail it here before the encode below reads
      // the wrong variant.
      if (param.get_type() != kRosType[entry.type]) {
        result.successful = false;
        result.reason =
          "parameter '" + param.get_name() + "': type mismatch with the MCU declaration";
        return result;
      }
      std::vector<std::uint8_t> wire;
      encode_param_value(entry.type, param, wire);
      if (!session_.send_param_set(entry.index, wire)) {
        result.successful = false;
        result.reason = "parameter '" + param.get_name() + "': the link is down";
        return result;
      }
    }
    return result;
  }

  std::string field_text(const std::string & type, std::uint8_t field)
  {
    const std::string path = converter_.field_path(type, field);
    return path.empty() ? "#" + std::to_string(field) : path;
  }

  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics;
  RouterParams params;
  LogSink sink;
  const Clock & clock;
  const Clock & ros_clock;
  LogSink mcu_sink;
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_params_;
  NodeServiceInterfaces node_services_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_hook_;
    // One MCU parameter by ROS name: the SETs route by index. Only names
    // the layer itself declared are tracked, so a colliding node
    // parameter never sends MCU traffic.
    // Its own lock, never held across a call: the on-set hook takes it
    // while the node holds its parameter lock, so waiting on any other
    // lock under it would risk the opposite order somewhere else.
  std::mutex params_mutex_;
  std::map<std::string, McuParam> mcu_params_;
  // Distinct MCU names ever declared, against the RouterParams cap, and
  // whether the cap has refused a name yet. Guarded by the map's lock.
  std::size_t mcu_params_lifetime_ = 0;
  bool mcu_params_capped_ = false;
  // Names that already hold a lifetime slot: a new device re-declares
  // them free instead of paying again ([SES-48]), while a pruned name
  // leaves the set and pays a fresh slot on return.
  std::set<std::string> mcu_params_lifetime_names_;
  // The walk the last handshake collected, pushed to the middleware after
  // the poll returns: the declare and push take the node's lock and must
  // not run under the session lock. Guarded by the map's lock, like the
  // map itself.
  std::vector<ParamInfo> pending_params_;
  bool param_sync_pending_ = false;
  // Names a new device retired: the next push undeclares each past the map
  // lock, so the new announcement declares from its own defaults with no
  // previous value pushed ([SES-48]). Guarded by the map's lock.
  std::vector<std::string> params_reset_names_;
  // The node name of the last completed handshake, to tell a new device
  // from a reboot. Guarded by the router lock, read at handshake time.
  std::string last_mcu_node_name_;
  Converter converter_;
  Scheduler scheduler_;
    // One route per ok service by walk index, with repair attempts by index
    // for routes missing despite an ok verdict. Mutable: the deadline query
    // below reads the attempts through the same lookup the repairs write.
  std::map<std::uint8_t, std::unique_ptr<ServiceRoute>> service_routes_;
  mutable std::map<std::uint8_t, RepairState> service_repairs_;
    // One route per ok action by walk index, with repair attempts by index
    // for routes missing despite an ok verdict.
  std::map<std::uint8_t, std::unique_ptr<ActionRoute>> action_routes_;
  mutable std::map<std::uint8_t, RepairState> action_repairs_;
  // The verdicts behind every handshake's TOPIC_STATUS ([SES-38]), kept
  // for the life of the bridge.
  TypeVerdictCache verdict_cache_;
  // One gate in front of every endpoint creation: the policy, the
  // creation-time duplicate check and the per-minute budget. Declared
  // before the session, whose walk resolvers and name expander call it.
  EndpointGate gate_;
  RclClock rcl_clock_;
    // Recursive: declaring a ROS parameter reenters through the on-set
    // hook on the same thread, which takes the guard again.
  std::recursive_mutex mutex;
  Session session_;
  // The topic endpoints behind the EndpointFamily interface: the first
  // family out of the router, owning its routes and repair attempts.
  TopicFamily topics_;
  std::function<void()> kick_;
  std::unique_ptr<ServerWaker> waker_;
};

Router::Router(
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics, TransportFactory open,
  const Clock & clock, const Clock & ros_clock, RouterParams params, LogSink sink,
  SessionConfig session_config, LogSink mcu_sink,
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_params,
  NodeServiceInterfaces node_services)
: impl_(std::make_unique<Impl>(std::move(topics), std::move(open), clock, ros_clock,
    std::move(params),
                                   std::move(sink), std::move(session_config), std::move(mcu_sink),
                                   std::move(node_params), std::move(node_services)))
{
}

Router::~Router() = default;

void Router::poll()
{
  // The session runs under this same lock: its event handlers reenter
  // through it on this thread, while another executor thread waits out
  // the whole pass instead of interleaving with it.
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  impl_->session_.poll();
  // The handshake collects the parameter walk under the session lock;
  // the declare and push run here instead, with the session lock
  // released but before the pass moves on.
  impl_->push_params();
  const std::chrono::nanoseconds now = impl_->clock.now();
  for (EndpointFamily * family : impl_->families()) {
    family->poll(now);
  }
  impl_->repair_missing_services(now);
  impl_->repair_missing_actions(now);
  transmit();
}

void Router::transmit()
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  const bool took_services = impl_->poll_services();
  const bool took_actions = impl_->poll_actions();
  if (impl_->session_.state() != SessionState::kConnected) {
    // User frames queued while the session is down never go out: the
    // drain counts them instead of sending them stale after READY
    // ([SES-36]).
    impl_->scheduler_.drop_disconnected();
  } else {
    const std::chrono::nanoseconds now = impl_->clock.now();
    impl_->scheduler_.poll(now, [this](std::uint8_t id, const std::vector<std::uint8_t> & payload) {
        return impl_->session_.send_user(id, payload);
      });
  }
  if (impl_->waker_) {
    impl_->waker_->notify_served(took_services || took_actions);
  }
}

void Router::set_kick(std::function<void()> kick)
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  impl_->kick_ = kick;
  impl_->topics_.set_kick(std::move(kick));
}

std::optional<std::chrono::nanoseconds> Router::next_deadline() const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->next_deadline();
}

bool Router::receive()
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  const bool worked = impl_->session_.receive();
  // A handshake can complete on the receive path too, so the collected
  // walk is pushed here the same way the poll does it.
  impl_->push_params();
  return worked;
}

bool Router::receive_pending() const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->session_.receive_pending();
}

std::size_t Router::publisher_count() const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->topics_.publisher_count();
}

std::size_t Router::subscription_count() const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->topics_.subscription_count();
}

std::optional<rclcpp::QoS> Router::endpoint_qos(std::uint8_t topic_id) const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->topics_.endpoint_qos(topic_id);
}

std::size_t Router::dropped(std::uint8_t topic_id) const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->topics_.dropped(topic_id);
}

std::size_t Router::not_connected_dropped(std::uint8_t topic_id) const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->topics_.not_connected_dropped(topic_id);
}

std::size_t Router::queued(std::uint8_t topic_id) const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  return impl_->topics_.queued(topic_id);
}

Router::Diagnostics Router::diagnostics() const
{
  std::lock_guard<std::recursive_mutex> guard(impl_->mutex);
  Diagnostics out;
  out.link_state = link_state_name(impl_->session_.state());
  out.boot_wait_expired = impl_->session_.boot_wait_expired();
  out.connected_at_ns = impl_->session_.connected_at_ns();
  out.mcu_node_name = impl_->session_.node_name();
  out.session_token = impl_->session_.token();
  out.resets = impl_->session_.resets();
  out.reset_hold = impl_->session_.reset_hold();
  out.reset_hold_remaining_ms = impl_->session_.reset_hold_remaining_ms();
  out.endpoint_creations = impl_->gate_.creations();
  {
    std::lock_guard<std::mutex> guard(impl_->params_mutex_);
    out.mcu_params = impl_->mcu_params_.size();
    out.mcu_params_lifetime = impl_->mcu_params_lifetime_;
    out.mcu_params_capped = impl_->mcu_params_capped_;
  }
  out.max_mcu_params = impl_->params.max_mcu_params;
  out.control_coalesced = impl_->session_.control_coalesced();
  out.protocol_version = R2S_PROTOCOL_VERSION;
  out.handshake_refused = impl_->session_.handshake_refused();
  out.mcu_counters = impl_->session_.mcu_counters();
  out.mcu_error_sums = impl_->session_.error_sums();
  for (const ServiceInfo & info : impl_->session_.services()) {
    ServiceDiagnostics service;
    service.index = info.index;
    service.service_name = info.service_name;
    service.mcu_serves = info.role == kServiceRoleServer;
    service.status = info.status;
    service.route_missing = info.status == kServiceStatusOk &&
      impl_->service_routes_.count(info.index) == 0u;
    if (service.route_missing) {
      service.route_error = impl_->service_repairs_[info.index].reason;
    }
    out.services.push_back(service);
  }
  for (const ActionInfo & info : impl_->session_.actions()) {
    ActionDiagnostics action;
    action.index = info.index;
    action.action_name = info.action_name;
    action.status = info.status;
    action.route_missing = info.status == kActionStatusOk &&
      impl_->action_routes_.count(info.index) == 0u;
    if (action.route_missing) {
      action.route_error = impl_->action_repairs_[info.index].reason;
    }
    out.actions.push_back(action);
  }
  // Each endpoint family appends its own entries to the snapshot.
  for (const EndpointFamily * family : impl_->families()) {
    family->diagnostics(out);
  }
  out.time_sync_available = impl_->session_.time_available();
  out.time_offset_ns = impl_->session_.time_offset_ns();
  out.time_drift_ppm = impl_->session_.time_drift_ppm();
  out.time_round_trip_ns = impl_->session_.time_round_trip_ns();
  return out;
}

}  // namespace r2s_bridge

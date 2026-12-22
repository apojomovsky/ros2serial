// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The host bridge node: parameters in, a Router out, woken by the port's
// readiness for the receive path and by ROS arrivals for the transmit path,
// and timed on a one-shot timer for everything else.
#include "r2s_bridge/bridge.hpp"

#include <rcl/error_handling.h>
#include <rcl/timer.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "r2s_bridge/diagnostics.hpp"
#include "r2s_bridge/steady_clock.hpp"
#include "r2s_bridge/termios_transport.hpp"

namespace r2s_bridge
{
namespace
{

// Timed work runs on a one-shot timer armed for the next real deadline:
// the session's reconnect, boot, handshake, heartbeat, retry, ping and
// correction deadlines, the router's pacer, repairs and call timeouts, and
// the diagnostics period below. Anything that creates work re-arms it at
// once, so an idle link sleeps instead of sampling on a period.
constexpr std::chrono::microseconds kTimerFloor{1};
// Diagnostics ride the poll timer instead of their own: the poll reads the
// snapshot under the router lock. The deadline is wall-clock, so the
// period does not drift when polling slows.
constexpr std::chrono::seconds kDiagnosticsPeriod{1};

// The production clock the public constructor reads: stateless, so one
// instance serves every node built with the defaults.
const SteadyClock & default_clock()
{
  static const SteadyClock clock;
  return clock;
}
// Every construction-time parameter is read-only: a runtime set fails,
// so a launch file or a startup override fixes the link before it opens.
rcl_interfaces::msg::ParameterDescriptor read_only()
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}

// A read-only integer parameter bounded from below, with no upper bound.
rcl_interfaces::msg::ParameterDescriptor read_only_int_at_least(std::int64_t from)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor = read_only();
  rcl_interfaces::msg::IntegerRange range;
  range.from_value = from;
  range.to_value = std::numeric_limits<int>::max();
  range.step = 1;
  descriptor.integer_range.push_back(range);
  return descriptor;
}

// A read-only integer parameter bounded on both sides.
rcl_interfaces::msg::ParameterDescriptor read_only_int_between(std::int64_t from, std::int64_t to)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor = read_only();
  rcl_interfaces::msg::IntegerRange range;
  range.from_value = from;
  range.to_value = to;
  range.step = 1;
  descriptor.integer_range.push_back(range);
  return descriptor;
}

// A read-only double parameter bounded from below, with no upper bound.
rcl_interfaces::msg::ParameterDescriptor read_only_double_at_least(double from)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor = read_only();
  rcl_interfaces::msg::FloatingPointRange range;
  range.from_value = from;
  range.to_value = std::numeric_limits<double>::max();
  range.step = 0.0;
  descriptor.floating_point_range.push_back(range);
  return descriptor;
}

// The baud constraint names the supported rates, which no range can.
std::string baud_constraints()
{
  std::string out = "One of the supported termios rates: ";
  bool first = true;
  for (const int rate : supported_bauds()) {
    if (!first) {
      out += ", ";
    }
    first = false;
    out += std::to_string(rate);
  }
  return out;
}

}  // namespace
Bridge::Bridge(const rclcpp::NodeOptions & options)
: Bridge(options, TransportFactory{}, default_clock())
{
}

Bridge::Bridge(
  const rclcpp::NodeOptions & options, TransportFactory open,
  const Clock & clock)
: rclcpp::Node("r2s_bridge", options), clock_(clock),
  ros_clock_([this]() {return now().nanoseconds();})
{
  rcl_interfaces::msg::ParameterDescriptor baud_descriptor = read_only();
  baud_descriptor.additional_constraints = baud_constraints();
  declare_parameter<std::string>("port", "/dev/ttyACM0", read_only());
  declare_parameter<int>("baud", 115200, baud_descriptor);
  declare_parameter<bool>("low_latency", true, read_only());
  declare_parameter<bool>("hupcl", true, read_only());
  declare_parameter<int>("boot_wait_ms", 2500, read_only_int_at_least(1));
  declare_parameter<std::string>("node_map", "", read_only());
  declare_parameter<std::string>("expected_node_name", "", read_only());
  declare_parameter<int>("reconnect_period_ms", 1000, read_only_int_at_least(1));
  declare_parameter<int>("heartbeat_period_ms", 500, read_only_int_at_least(1));
  declare_parameter<int>("link_timeout_ms", 2000, read_only_int_at_least(1));
  declare_parameter<int>("max_resets_per_minute", 10, read_only_int_at_least(1));
  declare_parameter<int>("max_params", 255, read_only_int_between(1, 255));
  declare_parameter<int>("max_services", 255, read_only_int_between(1, 255));
  declare_parameter<int>("max_actions", 255, read_only_int_between(1, 255));
  declare_parameter<int>("max_mcu_params", 255, read_only_int_at_least(1));
  declare_parameter<int>("mcu_log.max_lines_per_sec", 20, read_only_int_at_least(0));
  declare_parameter<bool>("time_sync.enabled", true, read_only());
  declare_parameter<int>("time_sync.period_ms", 5000, read_only_int_between(1, 5000));
  declare_parameter<double>("rate_limit.default_hz", 0.0, read_only_double_at_least(0.0));
  declare_parameter<std::vector<std::string>>(
    "rate_limit.overrides", std::vector<std::string>{}, read_only());
  declare_parameter<int>("tx_budget_pct", 50, read_only_int_between(0, 100));
  declare_parameter<int>("qos_depth", 10, read_only_int_at_least(1));
  declare_parameter<std::vector<std::string>>(
    "qos.overrides", std::vector<std::string>{}, read_only());
  declare_parameter<std::vector<std::string>>(
    "names.allow", std::vector<std::string>{}, read_only());

  // The bridge's own lines stay on the node logger; the MCU's lines go to
  // the mcu child, so they reach /rosout under <node>.mcu (docs/00-design.md,
  // E4) with the severity the log frame names.
  const rclcpp::Logger mcu_log = get_logger().get_child("mcu");
  const auto forward_mcu_log = [mcu_log](SessionLog level, const std::string & text) {
      switch (level) {
        case SessionLog::kDebug:
          RCLCPP_DEBUG(mcu_log, "%s", text.c_str());
          break;
        case SessionLog::kInfo:
          RCLCPP_INFO(mcu_log, "%s", text.c_str());
          break;
        case SessionLog::kWarning:
          RCLCPP_WARN(mcu_log, "%s", text.c_str());
          break;
        case SessionLog::kError:
          RCLCPP_ERROR(mcu_log, "%s", text.c_str());
          break;
        case SessionLog::kFatal:
          RCLCPP_FATAL(mcu_log, "%s", text.c_str());
          break;
      }
    };
  const auto forward_log = [this](SessionLog level, const std::string & text) {
      switch (level) {
        case SessionLog::kDebug:
          RCLCPP_DEBUG(get_logger(), "%s", text.c_str());
          break;
        case SessionLog::kError:
          RCLCPP_ERROR(get_logger(), "%s", text.c_str());
          break;
        case SessionLog::kWarning:
          RCLCPP_WARN(get_logger(), "%s", text.c_str());
          break;
        case SessionLog::kInfo:
          RCLCPP_INFO(get_logger(), "%s", text.c_str());
          break;
        case SessionLog::kFatal:
          RCLCPP_FATAL(get_logger(), "%s", text.c_str());
          break;
      }
    };
  RouterParams pacing;
  pacing.rate_default_hz = get_parameter("rate_limit.default_hz").as_double();
  pacing.rate_limits =
    parse_rate_overrides(get_parameter("rate_limit.overrides").as_string_array());
  pacing.qos_overrides =
    parse_qos_overrides(get_parameter("qos.overrides").as_string_array());
  pacing.names_allow =
    parse_names_allow(get_parameter("names.allow").as_string_array());
  pacing.tx_budget_pct = static_cast<int>(get_parameter("tx_budget_pct").as_int());
  // The declared ranges already refused a nonsense depth or cap above, and
  // the router checks them again for its direct users.
  pacing.max_mcu_params =
    static_cast<std::size_t>(static_cast<int>(get_parameter("max_mcu_params").as_int()));
  pacing.qos_depth =
    static_cast<std::size_t>(static_cast<int>(get_parameter("qos_depth").as_int()));
  // A rate without a termios constant fails here, naming the value, while
  // the open would only retry the same port silently on its period.
  const int baud = static_cast<int>(get_parameter("baud").as_int());
  const std::vector<int> bauds = supported_bauds();
  if (std::find(bauds.begin(), bauds.end(), baud) == bauds.end()) {
    throw std::invalid_argument("r2s_bridge: unsupported baud " + std::to_string(baud));
  }
  pacing.baud = baud;

  SessionConfig link;
  link.expected_node_name = get_parameter("expected_node_name").as_string();
  link.reconnect_period_ms = static_cast<int>(get_parameter("reconnect_period_ms").as_int());
  link.boot_wait_ms = static_cast<int>(get_parameter("boot_wait_ms").as_int());
  link.heartbeat_period_ms = static_cast<int>(get_parameter("heartbeat_period_ms").as_int());
  link.link_timeout_ms = static_cast<int>(get_parameter("link_timeout_ms").as_int());
  link.max_resets_per_minute =
    static_cast<int>(get_parameter("max_resets_per_minute").as_int());
  link.max_params = static_cast<int>(get_parameter("max_params").as_int());
  link.max_services = static_cast<int>(get_parameter("max_services").as_int());
  link.max_actions = static_cast<int>(get_parameter("max_actions").as_int());
  // A flooding sketch fills no log: the session drops MCU lines past this
  // rate and reports the count ([LOG-6]). Zero sets no limit. The declared
  // range already refused a negative rate above.
  link.mcu_log_max_lines_per_sec =
    static_cast<int>(get_parameter("mcu_log.max_lines_per_sec").as_int());
  // The session refuses a period outside 1 to 5000 ms, because SES-25
  // needs a correction at least every 5 s.
  link.time_sync_enabled = get_parameter("time_sync.enabled").as_bool();
  // Published from the session's own thread on every open and close; the
  // waitable is made below, so the first open lands before it exists and
  // the watch is installed from the descriptor it left behind.
  link.on_port = [this](int fd) {on_port(fd);};
  link.time_sync_period_ms = static_cast<int>(get_parameter("time_sync.period_ms").as_int());
  TermiosOptions serial;
  serial.port = get_parameter("port").as_string();
  serial.baud = pacing.baud;
  serial.low_latency = get_parameter("low_latency").as_bool();
  serial.hupcl = get_parameter("hupcl").as_bool();

  NodeServiceInterfaces node_services;
  node_services.base = get_node_base_interface();
  node_services.graph = get_node_graph_interface();
  node_services.services = get_node_services_interface();
  // An empty factory means the serial port named above: tests pass their
  // own link, while production opens the port on every reconnect.
  if (!open) {
    open = [serial]() {
        return std::unique_ptr<Transport>(new TermiosTransport(serial));
      };
  }
  router_ = std::make_unique<Router>(
    get_node_topics_interface(), std::move(open), clock_, ros_clock_,
    std::move(pacing), forward_log, std::move(link), forward_mcu_log,
    get_node_parameters_interface(), std::move(node_services));
  // One group for every entity: the default mutually exclusive group the
  // timer and the routes already share, so a multi-threaded executor
  // still runs one bridge callback at a time.
  const auto group = get_node_base_interface()->get_default_callback_group();
  // The transmit path is woken by ROS arrivals, not by the timer: the
  // kick watches no descriptor and runs the transmit half when the
  // executor schedules it. The router is told before any route exists,
  // so no callback can fire unkicked.
  kick_ = std::make_shared<LinkWaitable>(
    get_node_base_interface()->get_context(), [this]() {on_ros_work();});
  get_node_waitables_interface()->add_waitable(kick_, group);
  kick_->watch(-1);
  router_->set_kick([this] {kick_->trigger();});
  diagnostics_hardware_id_ = serial.port;
  diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  // The receive path is woken by the port, not by the timer: the waitable
  // watches the descriptor the session publishes on every open, and runs
  // the receive half when the executor schedules it. A link without a
  // descriptor leaves it inert and the timer as the only reader, as before.
  link_ = std::make_shared<LinkWaitable>(
    get_node_base_interface()->get_context(), [this]() {on_readable();});
  get_node_waitables_interface()->add_waitable(link_, group);
  link_->watch(link_fd_);
  arm_timer();
}

void Bridge::on_port(int fd)
{
  {
    std::lock_guard<std::mutex> guard(mutex_);
    link_fd_ = fd;
  }
  if (link_) {
    link_->watch(fd);
  }
  arm_timer();
}

void Bridge::on_readable()
{
  // A pass that stops on its bound leaves work behind with an empty kernel
  // queue, which would park the helper: re-arming picks the remainder up
  // on the next executor pass instead of the next byte.
  router_->receive();
  if (router_->receive_pending() && link_ && link_->watched() >= 0) {
    link_->trigger();
  }
  arm_timer();
}

void Bridge::on_ros_work()
{
  router_->transmit();
  arm_timer();
}

void Bridge::arm_timer()
{
    // One timer for the bridge's life, re-armed for the next deadline:
    // every replaced timer kept its middleware state alive behind the
    // executor, so re-arming on a live link grew without bound.
  if (!router_) {
        // The session opens the port while the router is still being built,
        // so this runs before the member holds it: the arm at the end of
        // construction covers that open.
    return;  // GCOVR_EXCL_LINE: no test observes the router mid-construction.
  }
  if (!get_node_base_interface()->get_context()->is_valid()) {
        // The executor runs one last callback past shutdown, and arming
        // then throws out of rcl instead of going quiet.
    return;  // GCOVR_EXCL_LINE: arming past shutdown needs a dead context.
  }
  const auto next = next_deadline();
  const std::chrono::nanoseconds now = clock_.now();
  const std::chrono::nanoseconds delay =
    clamp_delay(now, next.value_or(now + kTimerCeiling));
  if (!timer_) {
    timer_ = create_wall_timer(delay, [this]() {poll();});
    return;
  }
  // The rcl period moves while the C++ object stays put: exchanging and
  // resetting re-arms the same timer instead of replacing it. The C++
  // layer offers no period setter on this distro, so the exchange goes
  // through the handle the timer still owns.
  rcl_timer_t * handle =
    const_cast<rcl_timer_t *>(timer_->get_timer_handle().get());
  int64_t old_period = 0;
  // GCOVR_EXCL_START: the exchange fails only on a dead timer or a zero
  // period, while the guard above keeps a dead context out and the clamp
  // floor keeps the delay positive, which no test stages past.
  if (rcl_timer_exchange_period(
      handle, static_cast<int64_t>(delay.count()), &old_period) != RCL_RET_OK)
  {
    rcl_reset_error();
    throw std::runtime_error("r2s_bridge::Bridge: cannot re-arm its timer");
  }
  // GCOVR_EXCL_STOP
  timer_->reset();
}

std::optional<std::chrono::nanoseconds> Bridge::next_deadline() const
{
  std::optional<std::chrono::nanoseconds> out = router_->next_deadline();
  std::chrono::nanoseconds last{0};
  {
    std::lock_guard<std::mutex> guard(mutex_);
    last = last_diagnostics_;
  }
  const std::chrono::nanoseconds diagnostics_due = last + kDiagnosticsPeriod;
  if (!out.has_value() || diagnostics_due < *out) {
    out = diagnostics_due;
  }
  return out;
}

std::chrono::nanoseconds Bridge::clamp_delay(
  std::chrono::nanoseconds now, std::chrono::nanoseconds deadline)
{
  if (deadline <= now) {
    return kTimerFloor;
  }
  return std::min(deadline - now, std::chrono::nanoseconds(kTimerCeiling));
}

const std::shared_ptr<LinkWaitable> & Bridge::link_waitable() const
{
  return link_;
}

void Bridge::poll()
{
  router_->poll();
  // The timer path bounds its pass the same way, so its remainder needs
  // the same re-arm as the readiness path's.
  if (router_->receive_pending() && link_ && link_->watched() >= 0) {
    link_->trigger();
  }
  // The period bounds the staleness of every value, while a transition
  // into or out of CONNECTED publishes on the poll that sees it: the
  // handshake wait judges the carried entry time, not the arrival. One
  // snapshot feeds both the edge and the content, so they never disagree.
  const Router::Diagnostics snapshot = router_->diagnostics();
  const bool connected = snapshot.link_state == "connected";
  const std::chrono::nanoseconds tick = clock_.now();
  bool publish = false;
  {
    std::lock_guard<std::mutex> guard(mutex_);
    publish = connected != last_connected_ || tick - last_diagnostics_ >= kDiagnosticsPeriod;
    last_connected_ = connected;
    if (publish) {
      last_diagnostics_ = tick;
    }
  }
  if (publish) {
    diagnostic_msgs::msg::DiagnosticArray message =
      diagnostics_message(snapshot, get_name(), diagnostics_hardware_id_);
    message.header.stamp = now();
    try {
      publish_diagnostics(message);
    } catch (const std::exception & error) {
      // A failed /diagnostics publish (a context shutting down under
      // the poll loop) is a dropped message, never an abort.
      RCLCPP_WARN(get_logger(), "topic '/diagnostics': failed to publish (%s)", error.what());
    }
  }
  arm_timer();
}

void Bridge::publish_diagnostics(const diagnostic_msgs::msg::DiagnosticArray & message)
{
  diagnostics_pub_->publish(message);
}

Bridge::~Bridge() = default;

}  // namespace r2s_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(r2s_bridge::Bridge)

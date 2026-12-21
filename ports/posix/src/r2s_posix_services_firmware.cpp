// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Services posix firmware: the runtime firmware's topics and timing plus the
 * services channel, so the end-to-end suite drives r2s::Service and r2s::Client
 * against a ROS client. The firmware serves reset and set_bool, and with
 * --trigger calls trigger (reset and trigger are std_srvs Trigger, set_bool is
 * std_srvs SetBool) and reports the call's outcome on log_text. It also
 * publishes a UInt16 counter beside battery, so the suite drives a bundled
 * scalar type. Publish intervals come from the monotonic clock rather than
 * the skewed port tick, so they stay true-time under --tick-skew-ppm. */

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include "ros2serial.h"

#include <builtin_interfaces/msg/time.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "r2s/r2s.h"
#include "r2s/r2s_session.h"
#include "r2s/service.hpp"

#include "r2s_posix_options.h"
#include "r2s_posix_params.h"
#include "r2s_posix_port.h"

/* One log line per this many ms while connected, so the log test sees the
 * whole severity range. */
#define LOG_PERIOD_MS 2000u

/* How long to wait before retrying the MCU's call: the bridge builds its
 * client route at the handshake, so a call that beats it comes back refused
 * and the next attempt finds the route. */
#define TRIGGER_RETRY_MS 250u

/* The echo publisher the callback reaches: set once the topics register, so
 * a frame that arrives before the table closes has nowhere to go. */
static r2s::Publisher<geometry_msgs::msg::Twist> *s_echo;

static uint32_t s_cmd_vel_count;

void on_cmd_vel(const geometry_msgs::msg::Twist & msg)
{
  s_cmd_vel_count++;
  fprintf(stderr, "r2s_posix: cmd_vel n=%lu\n", (unsigned long)s_cmd_vel_count);
  /* Best effort echo, as in the runtime firmware. */
  if (s_echo != NULL) {
    r2s_status_t echo_rc = s_echo->publish(msg);
    (void)echo_rc;
  }
}

/* Answers reset the way the C firmware does: success with the MCU's own
 * text, so the ROS call proves the round trip carries MCU content. */
static void on_reset(
  const std_srvs::srv::Trigger::Request & req, std_srvs::srv::Trigger::Response & res)
{
  (void)req;
  res.success = 1u;
  (void)snprintf(res.message, sizeof res.message, "%s", "ok");
}

/* Answers set_bool with the request's own value, so the ROS call proves the
 * round trip carries the request data as well as MCU content. */
static void on_set_bool(
  const std_srvs::srv::SetBool::Request & req, std_srvs::srv::SetBool::Response & res)
{
  res.success = req.data;
  (void)snprintf(res.message, sizeof res.message, "%s", "ok");
}

static uint64_t now_ms()
{
  struct timespec ts;

  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000u +
         static_cast<uint64_t>(ts.tv_nsec) / 1000000u;
}

static void usage(FILE *out)
{
  fprintf(out, "Usage: r2s_posix_services_firmware PORT [--node NAME] [--rate HZ]\n"
                 "           [--pub NAME | --no-pub] [--sub NAME | --no-sub]\n"
                 "           [--echo NAME | --no-echo] [--time-now NAME | --no-time-now]\n"
                 "           [--log-text NAME | --no-log-text] [--log-lines] [--tick-skew-ppm PPM]\n"
                 "           [--trigger]\n");
}

/* One log_text line: the value as 8 hex digits. The bundled String bound
 * holds 16 characters, so the 8 digits fit with room to spare. */
static bool publish_log_text(r2s::Publisher<std_msgs::msg::String> *pub, uint32_t value)
{
  std_msgs::msg::String msg;

  for (uint8_t i = 0u; i < 8u; i++) {
    int digit = static_cast<int>((value >> 28u) & 0xFu);

    msg.data[i] = static_cast<char>(digit < 10 ? '0' + digit : 'a' + (digit - 10));
    value <<= 4u;
  }
  msg.data[8] = '\0';
  return pub->publish(msg) == R2S_OK;
}

static void parse_options(int argc, char **argv, struct r2s_posix_options *opts)
{
  int i;

  r2s_posix_options_init(opts, argv[1]);
  for (i = 2; i < argc; i++) {
    const char *arg = argv[i];

    if (r2s_posix_parse_common(opts, argc, argv, &i, usage) != 0) {
      continue;
    }
    if (strcmp(arg, "--trigger") == 0) {
      opts->trigger = 1u;
    } else {
      fprintf(stderr, "r2s_posix: unknown option '%s'\n", arg);
      usage(stderr);
      exit(2);
    }
  }
  r2s_posix_check_name("--node", opts->node, usage);
}

int main(int argc, char **argv)
{
  struct r2s_posix_options opts;
  uint64_t interval;
  uint64_t last_pub;
  uint64_t last_time;
  uint64_t last_log = 0u;
  uint32_t sent = 0u;
  uint8_t log_booted = 0u;
  uint8_t trigger_called = 0u;
  uint64_t trigger_last_try = 0u;

  setvbuf(stderr, NULL, _IONBF, 0);
  if (argc < 2) {
    usage(stderr);
    return 2;
  }
  if (strcmp(argv[1], "--help") == 0 || strcmp(argv[1], "-h") == 0) {
    usage(stdout);
    return 0;
  }
  parse_options(argc, argv, &opts);
  r2s_posix_set_tick_skew_ppm(opts.skew_ppm);
  if (r2s_posix_open(opts.port) < 0) {
    fprintf(stderr, "r2s_posix: cannot open '%s': %s\n", opts.port, strerror(errno));
    return 1;
  }
  /* Function-local objects, so the command line is parsed before anything
   * registers: a dropped topic is never constructed. The services carry
   * their own records, so they live as long as the node spins. The names
   * below are literals or argv entries, so they outlive the firmware; the
   * wrapper records that promise at each call site. */
  static r2s::Node node(r2s::static_name(opts.node));
  r2s::Publisher<std_msgs::msg::Float32> *battery_pub = NULL;
  r2s::Publisher<std_msgs::msg::UInt16> *counter_pub = NULL;
  r2s::Publisher<std_msgs::msg::String> *log_pub = NULL;
  r2s::Publisher<builtin_interfaces::msg::Time> *time_pub = NULL;
  if (opts.pub != NULL) {
    static r2s::Publisher<std_msgs::msg::Float32> pub(node, r2s::static_name(opts.pub));
    battery_pub = &pub;
  }
  {
    static r2s::Publisher<std_msgs::msg::UInt16> counter16(node, "counter16");
    counter_pub = &counter16;
  }
  if (opts.sub != NULL) {
    static r2s::Subscription<geometry_msgs::msg::Twist> sub(
      node, r2s::static_name(opts.sub), on_cmd_vel);
  }
  if (opts.echo != NULL) {
    static r2s::Publisher<geometry_msgs::msg::Twist> echo(node, r2s::static_name(opts.echo));
    s_echo = &echo;
  }
  if (opts.log_text != NULL) {
    static r2s::Publisher<std_msgs::msg::String> log_text(
      node, r2s::static_name(opts.log_text));
    log_pub = &log_text;
  }
  if (opts.time_now != NULL) {
    static r2s::Publisher<builtin_interfaces::msg::Time> time_now(
      node, r2s::static_name(opts.time_now));
    time_pub = &time_now;
  }
  static r2s::Service<std_srvs::srv::Trigger> reset_srv(node, "reset", on_reset);
  static r2s::Service<std_srvs::srv::SetBool> set_bool_srv(node, "set_bool", on_set_bool);
  static r2s::Client<std_srvs::srv::Trigger> trigger_cli(node, "trigger");
  /* The parameter table the bridge walks after the topics: configured
   * before the first spin, so the first HELLO already announces it. */
  if (r2s_posix_params_init() != 0) {
    fprintf(stderr, "r2s_posix: cannot configure parameters\n");
    return 2;
  }
  /* The first spin binds the table the objects registered: a name the
   * announce cannot hold refuses here, before the ready line, instead of
   * failing the handshake with no detail. */
  node.spin_some();
  if (node.registration_error() != 0 || !reset_srv.ok() ||
    !set_bool_srv.ok() || !trigger_cli.ok())
  {
    fprintf(stderr, "r2s_posix: cannot configure node '%s'\n", opts.node);
    return 2;
  }
  fprintf(stderr, "r2s_posix: ready node=%s rate=%u\n", opts.node, opts.rate);
  interval = static_cast<uint64_t>(1000u / opts.rate);
  last_pub = now_ms();
  last_time = last_pub;
  for (;; ) {
    uint64_t now = 0u;

    node.spin_some();
    now = now_ms();
    if (!node.connected()) {
      /* Offline there are no samples, so the clock resyncs instead of
       * queueing a burst for the reconnect. The call restarts, since
       * the host forgets an outstanding request with the session. */
      last_pub = now;
      last_time = now;
      trigger_called = 0u;
      trigger_last_try = 0u;
      r2s_posix_sleep_1ms();
      continue;
    }
    if (opts.log_lines != 0u && (now - last_log) >= LOG_PERIOD_MS) {
      r2s_posix_emit_log_lines();
      last_log = now;
    }
    if (opts.log_text != NULL && log_booted == 0u) {
      /* A boot line that fails to publish is retried until it sends.
       * It carries the assigned session token, so the host sees what
       * the firmware stored. */
      if (publish_log_text(log_pub, r2s_session_token())) {
        log_booted = 1u;
      }
    }
    /* Applied SETs print here, so the suite reads the live values. */
    r2s_posix_params_report();
    if (opts.trigger != 0u && trigger_called == 0u) {
      /* The call blocks until its answer, a refusal or the call
       * timeout, so the loop stalls while it waits: a firmware that
       * publishes on a schedule leaves this off rather than paying
       * that stall on every connection. A refused call retries on a
       * spacing, since the bridge builds its client route at the
       * handshake. The answer's marker goes out on log_text, which is
       * how the service scenario observes the round trip. */
      if (trigger_last_try == 0u || (now - trigger_last_try) >= TRIGGER_RETRY_MS) {
        std_srvs::srv::Trigger::Request req;
        std_srvs::srv::Trigger::Response res;

        trigger_last_try = now;
        req.structure_needs_at_least_one_member = 0u;
        if (trigger_cli.call(req, res)) {
          trigger_called = 1u;
          if (opts.log_text != NULL) {
            (void)publish_log_text(log_pub, 0x5E000000u);
          }
        }
      }
    }
    if (battery_pub != NULL) {
      /* Every missed tick is still owed: one frame per missed interval
       * keeps the count whole when the host steals the firmware tick. */
      while ((now - last_pub) >= interval) {
        std_msgs::msg::Float32 msg;
        std_msgs::msg::UInt16 count;

        msg.data = static_cast<float>(sent);
        if (battery_pub->publish(msg) != R2S_OK) {
          break;
        }
        count.data = static_cast<uint16_t>(sent & 0xFFFFu);
        if (counter_pub != NULL) {
          r2s_status_t counter_rc = counter_pub->publish(count);
          (void)counter_rc;
        }
        sent++;
        last_pub += interval;
        if (opts.log_text != NULL && sent % 10u == 0u) {
          (void)publish_log_text(log_pub, sent);
        }
      }
    } else {
      r2s_posix_sleep_1ms();
    }
    if (time_pub != NULL && r2s_time_synced() != 0u) {
      /* One stamp per interval, no catch-up: a stalled link skips
       * samples the host would read as the past. */
      if ((now - last_time) >= interval) {
        builtin_interfaces::msg::Time stamp;
        r2s_time_t anchored = r2s_now();

        stamp.sec = anchored.sec;
        stamp.nanosec = anchored.nanosec;
        if (time_pub->publish(stamp) == R2S_OK) {
          last_time = now;
        }
      }
    }
  }
  return 0;
}

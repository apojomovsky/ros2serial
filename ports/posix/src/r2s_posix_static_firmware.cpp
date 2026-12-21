// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Static posix firmware: the same Float32, Twist, String, Time and JointState
 * topics as the generated C firmware, announced from a fixed R2S_TOPICS list
 * through the static C++ API, so the end-to-end suite drives the static path
 * as a process on a pty. The command line mirrors the C firmware's, and the
 * topics announce in the same order with IDs from 16. Renaming or dropping
 * a row is rejected: the static list fixes the announce, so only
 * --no-log-text silences its traffic while staying announced. */

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define R2S_TOPICS(X) \
  X(Publisher, std_msgs::msg::Float32, battery_pub, "battery") \
  X(Subscription, geometry_msgs::msg::Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel) \
  X(Publisher, geometry_msgs::msg::Twist, echo_vel_pub, "echo_vel") \
  X(Publisher, std_msgs::msg::String, log_text_pub, "log_text") \
  X(Publisher, builtin_interfaces::msg::Time, time_now_pub, "time_now") \
  X(Subscription, sensor_msgs::msg::JointState, joints_sub, "joints", on_joints)
#include "ros2serial.h"

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

#include <geometry_msgs/msg/twist.hpp>

#include "r2s/r2s.h"
#include "r2s/r2s_session.h"

#include "r2s_posix_options.h"
#include "r2s_posix_port.h"

/* Default topic names the command-line flags rename. */
static const char *const kDefaultPub = "battery";
static const char *const kDefaultSub = "cmd_vel";
static const char *const kDefaultEcho = "echo_vel";
static const char *const kDefaultLogText = "log_text";
static const char *const kDefaultTimeNow = "time_now";

/* The echo the callback publishes on: the static object always exists, so
 * a frame that arrives before the table closes is refused by the session
 * instead of reaching the callback with nowhere to go. */
static uint32_t s_cmd_vel_count;

void on_cmd_vel(const geometry_msgs::msg::Twist & msg)
{
  s_cmd_vel_count++;
  fprintf(stderr, "r2s_posix: cmd_vel n=%lu\n", (unsigned long)s_cmd_vel_count);
  /* Best effort echo for scenario 3: five messages on an idle link never
   * fill the port, so the return carries no signal the test would use. */
  r2s_status_t echo_rc = echo_vel_pub.publish(msg);
  (void)echo_rc;
}

static uint32_t s_joints_count;

void on_joints(const sensor_msgs::msg::JointState & msg)
{
  (void)msg;
  s_joints_count++;
  fprintf(stderr, "r2s_posix: joints n=%lu\n", (unsigned long)s_joints_count);
}

static void usage(FILE *out)
{
  fprintf(out, "Usage: r2s_posix_static_firmware PORT [--node NAME] [--rate HZ]\n"
                 "           [--pub NAME | --no-pub] [--sub NAME | --no-sub]\n"
                 "           [--echo NAME | --no-echo] [--time-now NAME | --no-time-now]\n"
                 "           [--joints NAME | --no-joints]\n"
                 "           [--log-text NAME | --no-log-text] [--log-lines] [--tick-skew-ppm PPM]\n");
}

/* Scratch name the node probe below configures: overlong candidates are
 * refused, and the static Node's first spin binds the launch name before
 * use. Static storage, so the pointer the core keeps stays valid until then. */
static char s_node_probe[R2S_MAX_FRAME];

/* Whether the core gate binds a node name of len x's with no topics: the
 * probe asks r2s_session_configure() itself instead of copying its sum. */
static uint8_t node_probe_fits(uint32_t len)
{
  uint32_t i;

  if (len >= (uint32_t)R2S_MAX_FRAME) {
    return 0u;
  }
  for (i = 0u; i < len; i++) {
    s_node_probe[i] = 'x';
  }
  s_node_probe[len] = '\0';
  return (uint8_t)(r2s_session_configure(s_node_probe, NULL, 0u) == R2S_OK);
}

/* Longest node name the core gate still binds: a binary search finds the
 * exact edge, so the configured name stays the length bound with no hidden
 * headroom. */
static size_t node_name_limit(void)
{
  uint32_t lo = 0u;
  uint32_t hi = (uint32_t)R2S_MAX_FRAME;

  if (node_probe_fits(0u) == 0u) {
    return 0u;
  }
  while (lo + 1u < hi) {
    uint32_t mid = lo + (hi - lo) / 2u;

    if (node_probe_fits(mid) != 0u) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return (size_t)lo;
}

/* A node name that would not fit the hello entry is rejected here, with its
 * length and the limit, instead of leaving the node unconnected with only
 * a handshake timeout to show for it. */
static void check_node_name(const char *flag, const char *name)
{
  size_t len;
  size_t limit;

  r2s_posix_check_name(flag, name, usage);
  len = strlen(name);
  limit = node_name_limit();
  if (len > limit) {
    fprintf(stderr, "r2s_posix: %s node name '%s' too long: %lu chars, limit %lu\n", flag, name,
      (unsigned long)len, (unsigned long)limit);
    usage(stderr);
    exit(2);
  }
}

/* A rename or a drop the static list cannot express: the announce carries
 * the compiled rows, so the flag fails here instead of silently keeping
 * the old name on the wire. */
static void reject_list_change(const char *flag, const char *name)
{
  fprintf(stderr, "r2s_posix: %s names '%s', but the static list fixes every topic\n", flag, name);
  usage(stderr);
  exit(2);
}

/* One log_text line: the value as 8 hex digits. The bundled String bound
 * holds 16 characters, so the 8 digits fit with room to spare. */
static bool publish_log_text(uint32_t value)
{
  std_msgs::msg::String msg;
  uint8_t i;

  memset(&msg, 0, sizeof msg);
  for (i = 0u; i < 8u; i++) {
    int digit = (int)((value >> 28u) & 0xFu);

    msg.data[i] = (char)(digit < 10 ? '0' + digit : 'a' + (digit - 10));
    value <<= 4u;
  }
  msg.data[8] = '\0';
  return log_text_pub.publish(msg) == R2S_OK;
}

/* One line per level every LOG_PERIOD_MS while connected, so the host log
 * test sees every severity. Plain text, which the bridge renders verbatim. */
#define LOG_PERIOD_MS 2000u

static void parse_options(int argc, char **argv, struct r2s_posix_options *opts)
{
  int i;

  r2s_posix_options_init(opts, argv[1]);
  for (i = 2; i < argc; i++) {
    const char *arg = argv[i];

    if (strcmp(arg, "--node") == 0) {
      opts->node = r2s_posix_take_value(argc, argv, &i, arg, usage);
    } else if (strcmp(arg, "--rate") == 0) {
      opts->rate = r2s_posix_take_rate(r2s_posix_take_value(argc, argv, &i, arg, usage), usage);
    } else if (strcmp(arg, "--pub") == 0) {
      reject_list_change(arg, r2s_posix_take_value(argc, argv, &i, arg, usage));
    } else if (strcmp(arg, "--sub") == 0) {
      reject_list_change(arg, r2s_posix_take_value(argc, argv, &i, arg, usage));
    } else if (strcmp(arg, "--echo") == 0) {
      reject_list_change(arg, r2s_posix_take_value(argc, argv, &i, arg, usage));
    } else if (strcmp(arg, "--log-text") == 0) {
      reject_list_change(arg, r2s_posix_take_value(argc, argv, &i, arg, usage));
    } else if (strcmp(arg, "--time-now") == 0) {
      reject_list_change(arg, r2s_posix_take_value(argc, argv, &i, arg, usage));
    } else if (strcmp(arg, "--joints") == 0) {
      reject_list_change(arg, r2s_posix_take_value(argc, argv, &i, arg, usage));
    } else if (strcmp(arg, "--tick-skew-ppm") == 0) {
      opts->skew_ppm = r2s_posix_take_skew(r2s_posix_take_value(argc, argv, &i, arg, usage), usage);
    } else if (strcmp(arg, "--no-pub") == 0) {
      reject_list_change(arg, kDefaultPub);
    } else if (strcmp(arg, "--no-sub") == 0) {
      reject_list_change(arg, kDefaultSub);
    } else if (strcmp(arg, "--no-echo") == 0) {
      reject_list_change(arg, kDefaultEcho);
    } else if (strcmp(arg, "--no-log-text") == 0) {
      /* The announce keeps the fixed rows, so the flag silences the
       * log_text traffic instead of dropping the topic. */
      opts->log_text = NULL;
    } else if (strcmp(arg, "--no-time-now") == 0) {
      reject_list_change(arg, kDefaultTimeNow);
    } else if (strcmp(arg, "--no-joints") == 0) {
      reject_list_change(arg, "joints");
    } else if (strcmp(arg, "--log-lines") == 0) {
      opts->log_lines = 1u;
    } else if (strcmp(arg, "--help") == 0 || strcmp(arg, "-h") == 0) {
      usage(stdout);
      exit(0);
    } else {
      fprintf(stderr, "r2s_posix: unknown option '%s'\n", arg);
      usage(stderr);
      exit(2);
    }
  }
  check_node_name("--node", opts->node);
}

int main(int argc, char **argv)
{
  struct r2s_posix_options opts;
  uint32_t interval;
  uint32_t last_pub;
  uint32_t last_time;
  uint32_t last_log = 0u;
  uint32_t sent = 0u;
  uint8_t log_booted = 0u;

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
  /* The node names the session at runtime; the topics stay the compiled
   * rows. The option probe above refused an overlong name, so the first
   * spin binds the static topic table instead of meeting it unconnected.
   * The name is a literal or an argv entry, so it outlives the firmware;
   * the wrapper records that promise at the call site. */
  static r2s::Node node(r2s::static_name(opts.node));
  node.spin_some();
  fprintf(stderr, "r2s_posix: ready node=%s rate=%u\n", opts.node, opts.rate);
  interval = (uint32_t)(1000u / opts.rate);
  last_pub = node.now();
  last_time = last_pub;
  for (;; ) {
    uint32_t now;

    node.spin_some();
    now = node.now();
    if (node.connected() == 0) {
      /* Offline there are no samples, so the clock resyncs instead of
       * queueing a burst for the reconnect. */
      last_pub = now;
      last_time = now;
      r2s_posix_sleep_1ms();
      continue;
    }
    if (opts.log_lines != 0u && (uint32_t)(now - last_log) >= LOG_PERIOD_MS) {
      r2s_posix_emit_log_lines();
      last_log = now;
    }
    if (opts.log_text != NULL && log_booted == 0u) {
      /* A boot line that fails to publish is retried until it sends.
       * It carries the assigned session token, so the host sees what
       * the firmware stored. */
      if (publish_log_text(r2s_session_token()) != 0) {
        log_booted = 1u;
      }
    }
    /* Every missed tick is still owed: one frame per missed interval
     * keeps the count whole when the host steals the firmware tick. */
    while ((uint32_t)(now - last_pub) >= interval) {
      std_msgs::msg::Float32 msg;

      msg.data = (float)sent;
      if (battery_pub.publish(msg) != R2S_OK) {
        break;
      }
      sent++;
      last_pub += interval;
      if (opts.log_text != NULL && sent % 10u == 0u) {
        (void)publish_log_text(sent);
      }
    }
    if (r2s_time_synced() != 0u) {
      /* One stamp per interval, no catch-up: a stalled link skips
       * samples the host would read as the past. */
      if ((uint32_t)(now - last_time) >= interval) {
        builtin_interfaces::msg::Time stamp;
        r2s_time_t anchored = r2s_now();

        stamp.sec = anchored.sec;
        stamp.nanosec = anchored.nanosec;
        if (time_now_pub.publish(stamp) == R2S_OK) {
          last_time = now;
        }
      }
    }
  }
  return 0;
}

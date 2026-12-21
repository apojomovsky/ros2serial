// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Runtime posix firmware: the same Float32, Twist, String and Time topics as
 * the generated C firmware, registered as r2s::Node objects while the
 * firmware runs, so the end-to-end suite drives the runtime registration path
 * as a process on a pty. The command line mirrors the C firmware's, and the
 * topics register in the same order with IDs from 16, so a dropped topic
 * is never registered and later topics shift up. The IDs live only in one
 * announce, so either numbering is consistent on the wire. */

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "ros2serial.h"

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

#include <geometry_msgs/msg/twist.hpp>

#include "r2s/r2s.h"
#include "r2s/r2s_session.h"

#include "r2s_posix_options.h"
#include "r2s_posix_params.h"
#include "r2s_posix_port.h"

/* A flood pass publishes at most this many samples before returning to the
 * tick, and reports its cumulative totals at most this often in ms. */
#define FLOOD_MAX_PER_PASS 64u
#define FLOOD_REPORT_MS 2000u

/* The echo publisher the callback reaches: set once the topics register, so
 * a frame that arrives before the table closes has nowhere to go. */
static r2s::Publisher<geometry_msgs::msg::Twist> *s_echo;

static uint32_t s_cmd_vel_count;

void on_cmd_vel(const geometry_msgs::msg::Twist & msg)
{
  s_cmd_vel_count++;
  fprintf(stderr, "r2s_posix: cmd_vel n=%lu\n", (unsigned long)s_cmd_vel_count);
  /* Best effort echo for scenario 3: five messages on an idle link never
   * fill the port, so the return carries no signal the test would use. */
  if (s_echo != NULL) {
    r2s_status_t echo_rc = s_echo->publish(msg);
    (void)echo_rc;
  }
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
  fprintf(out, "Usage: r2s_posix_runtime_firmware PORT [--node NAME] [--rate HZ]\n"
                 "           [--pub NAME | --no-pub] [--sub NAME | --no-sub]\n"
                 "           [--echo NAME | --no-echo] [--time-now NAME | --no-time-now]\n"
                 "           [--joints NAME | --no-joints]\n"
                 "           [--log-text NAME | --no-log-text] [--log-lines] [--tick-skew-ppm PPM]\n"
                 "           [--tx-free N] [--flood]\n");
}

/* The per-tick byte budget: 1 to 65534, since 0 would wedge the link and
 * 0xFFFF is the uncapped value the flag's absence keeps. */
static uint16_t take_tx_cap(const char *text)
{
  char *end;
  long cap;

  errno = 0;
  cap = strtol(text, &end, 10);
  if (end == text || *end != '\0' || errno == ERANGE || cap < 1L || cap > 65534L) {
    fprintf(stderr, "r2s_posix: --tx-free needs 1..65534, got '%s'\n", text);
    usage(stderr);
    exit(2);
  }
  return static_cast<uint16_t>(cap);
}

/* One log_text line: the value as 8 hex digits. The bundled String bound
 * holds 16 characters, so the 8 digits fit with room to spare. */
static bool publish_log_text(r2s::Publisher<std_msgs::msg::String> *pub, uint32_t value)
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
  return pub->publish(msg) == R2S_OK;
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

    if (r2s_posix_parse_common(opts, argc, argv, &i, usage) != 0) {
      continue;
    }
    if (strcmp(arg, "--joints") == 0) {
      opts->joints = r2s_posix_take_value(argc, argv, &i, arg, usage);
      r2s_posix_check_name(arg, opts->joints, usage);
    } else if (strcmp(arg, "--tx-free") == 0) {
      opts->tx_cap = take_tx_cap(r2s_posix_take_value(argc, argv, &i, arg, usage));
    } else if (strcmp(arg, "--flood") == 0) {
      opts->flood = 1u;
    } else if (strcmp(arg, "--no-joints") == 0) {
      opts->joints = NULL;
    } else {
      fprintf(stderr, "r2s_posix: unknown option '%s'\n", arg);
      usage(stderr);
      exit(2);
    }
  }
  if (opts->flood != 0u && opts->tx_cap == 0xFFFFu) {
    fprintf(stderr, "r2s_posix: --flood needs --tx-free\n");
    usage(stderr);
    exit(2);
  }
  r2s_posix_check_name("--node", opts->node, usage);
}

int main(int argc, char **argv)
{
  struct r2s_posix_options opts;
  uint32_t interval;
  uint32_t last_pub;
  uint32_t last_time;
  uint32_t last_log = 0u;
  uint32_t last_flood = 0u;
  uint32_t sent = 0u;
  uint32_t busy = 0u;
  uint8_t log_booted = 0u;
  uint8_t cap_armed = 0u;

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
   * registers: a dropped topic is never constructed. The names below are
   * literals or argv entries, so they outlive the firmware; the wrapper
   * records that promise at each call site. */
  static r2s::Node node(r2s::static_name(opts.node));
  r2s::Publisher<std_msgs::msg::Float32> *battery_pub = NULL;
  r2s::Publisher<std_msgs::msg::String> *log_pub = NULL;
  r2s::Publisher<builtin_interfaces::msg::Time> *time_pub = NULL;
  if (opts.pub != NULL) {
    static r2s::Publisher<std_msgs::msg::Float32> pub(node, r2s::static_name(opts.pub));
    battery_pub = &pub;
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
  if (opts.joints != NULL) {
    static r2s::Subscription<sensor_msgs::msg::JointState> joints(
      node, r2s::static_name(opts.joints), on_joints);
  }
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
  if (node.registration_error() != 0) {
    fprintf(stderr, "r2s_posix: cannot configure node '%s'\n", opts.node);
    return 2;
  }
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
      if (cap_armed != 0u) {
        cap_armed = 0u;
        r2s_posix_set_tx_cap(0xFFFFu);
      }
      r2s_posix_sleep_1ms();
      continue;
    }
    if (opts.tx_cap != 0xFFFFu && cap_armed == 0u) {
      /* The cap shapes steady-state traffic only: the handshake above
       * ran uncapped, so its longer frames always fit. */
      r2s_posix_set_tx_cap(opts.tx_cap);
      cap_armed = 1u;
    }
    /* Applied SETs print here, so the suite reads the live values. */
    r2s_posix_params_report();
    if (opts.log_lines != 0u && (uint32_t)(now - last_log) >= LOG_PERIOD_MS) {
      r2s_posix_emit_log_lines();
      last_log = now;
    }
    if (opts.log_text != NULL && log_booted == 0u) {
      /* A boot line that fails to publish is retried until it sends.
       * It carries the assigned session token, so the host sees what
       * the firmware stored. */
      if (publish_log_text(log_pub, r2s_session_token()) != 0) {
        log_booted = 1u;
      }
    }
    if (opts.pub != NULL) {
      if (opts.flood != 0u) {
        /* Saturate the link: publish until the port refuses, one
         * sample per attempt so the shed samples show as gaps in
         * the received values. Bounded per pass, so a build that
         * never refuses still returns to its tick. */
        uint16_t n;

        for (n = 0u; n < FLOOD_MAX_PER_PASS; n++) {
          std_msgs::msg::Float32 msg;
          r2s_status_t status;

          msg.data = static_cast<float>(sent);
          sent++;
          status = battery_pub->publish(msg);
          if (status == R2S_OK) {
            continue;
          }
          if (status == R2S_ERR_TX_BUSY) {
            busy++;
          }
          break;
        }
        if ((now - last_flood) >= FLOOD_REPORT_MS) {
          fprintf(stderr, "r2s_posix: flood sent=%lu busy=%lu\n", static_cast<unsigned long>(sent),
                            static_cast<unsigned long>(busy));
          last_flood = now;
        }
      } else {
        /* Every missed tick is still owed: one frame per missed interval
         * keeps the count whole when the host steals the firmware tick. */
        while ((uint32_t)(now - last_pub) >= interval) {
          std_msgs::msg::Float32 msg;

          msg.data = static_cast<float>(sent);
          if (battery_pub->publish(msg) != R2S_OK) {
            break;
          }
          sent++;
          last_pub += interval;
          if (opts.log_text != NULL && sent % 10u == 0u) {
            (void)publish_log_text(log_pub, sent);
          }
        }
      }
    } else {
      r2s_posix_sleep_1ms();
    }
    if (opts.time_now != NULL && r2s_time_synced() != 0u) {
      /* One stamp per interval, no catch-up: a stalled link skips
       * samples the host would read as the past. */
      if ((uint32_t)(now - last_time) >= interval) {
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

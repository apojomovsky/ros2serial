// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The shared option helpers: the defaults, the common flags and the small
 * parsing, log and sleep helpers. */
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "r2s/r2s.h"

#include "r2s_posix_options.h"
#include "r2s_posix_port.h"

void r2s_posix_options_init(struct r2s_posix_options *opts, const char *port)
{
  opts->port = port;
  opts->node = "r2s_posix";
  opts->pub = "battery";
  opts->sub = "cmd_vel";
  opts->echo = "echo_vel";
  opts->log_text = "log_text";
  opts->time_now = "time_now";
  opts->joints = "joints";
  opts->skew_ppm = 0;
  opts->rate = 10u;
  opts->tx_cap = 0xFFFFu;
  opts->log_lines = 0u;
  opts->flood = 0u;
  opts->trigger = 0u;
}

const char * r2s_posix_take_value(
  int argc, char **argv, int *i, const char *flag,
  r2s_posix_usage_fn usage)
{
  if (*i + 1 >= argc) {
    fprintf(stderr, "r2s_posix: %s needs a value\n", flag);
    usage(stderr);
    exit(2);
  }
  (*i)++;
  return argv[*i];
}

unsigned r2s_posix_take_rate(const char *text, r2s_posix_usage_fn usage)
{
  char *end;
  long rate;

  errno = 0;
  rate = strtol(text, &end, 10);
  if (end == text || *end != '\0' || errno == ERANGE || rate < (long)R2S_POSIX_RATE_MIN ||
    rate > (long)R2S_POSIX_RATE_MAX)
  {
    fprintf(stderr, "r2s_posix: --rate needs %u..%u, got '%s'\n", R2S_POSIX_RATE_MIN,
      R2S_POSIX_RATE_MAX, text);
    usage(stderr);
    exit(2);
  }
  return (unsigned)rate;
}

int32_t r2s_posix_take_skew(const char *text, r2s_posix_usage_fn usage)
{
  char *end;
  long skew;

  errno = 0;
  skew = strtol(text, &end, 10);
  if (end == text || *end != '\0' || errno == ERANGE || skew < (long)R2S_POSIX_SKEW_MIN_PPM ||
    skew > (long)R2S_POSIX_SKEW_MAX_PPM)
  {
    fprintf(stderr, "r2s_posix: --tick-skew-ppm needs %d..%d, got '%s'\n",
      R2S_POSIX_SKEW_MIN_PPM,
      R2S_POSIX_SKEW_MAX_PPM, text);
    usage(stderr);
    exit(2);
  }
  return (int32_t)skew;
}

void r2s_posix_check_name(const char *flag, const char *name, r2s_posix_usage_fn usage)
{
  if (name[0] == '\0') {
    fprintf(stderr, "r2s_posix: %s needs a non-empty name\n", flag);
    usage(stderr);
    exit(2);
  }
}

void r2s_posix_emit_log_lines(void)
{
  R2S_LOG_DEBUG("r2s log debug");
  R2S_LOG_INFO("r2s log info");
  R2S_LOG_WARN("r2s log warn");
  R2S_LOG_ERROR("r2s log error");
  R2S_LOG_FATAL("r2s log fatal");
}

void r2s_posix_sleep_1ms(void)
{
  const struct timespec req = {0, 1000000L};

  (void)nanosleep(&req, NULL);
}

void r2s_posix_startup(
  struct r2s_posix_options *opts, int argc, char **argv,
  r2s_posix_usage_fn usage, r2s_posix_parse_fn parse)
{
  setvbuf(stderr, NULL, _IONBF, 0);
  if (argc < 2) {
    usage(stderr);
    exit(2);
  }
  if (strcmp(argv[1], "--help") == 0 || strcmp(argv[1], "-h") == 0) {
    usage(stdout);
    exit(0);
  }
  parse(argc, argv, opts);
  r2s_posix_set_tick_skew_ppm(opts->skew_ppm);
  if (r2s_posix_open(opts->port) < 0) {
    fprintf(stderr, "r2s_posix: cannot open '%s': %s\n", opts->port, strerror(errno));
    exit(1);
  }
}

void r2s_posix_parse_common(
  struct r2s_posix_options *opts, int argc, char **argv, int *i,
  r2s_posix_usage_fn usage)
{
  const char *arg = argv[*i];

  if (strcmp(arg, "--node") == 0) {
    opts->node = r2s_posix_take_value(argc, argv, i, arg, usage);
  } else if (strcmp(arg, "--rate") == 0) {
    opts->rate = r2s_posix_take_rate(r2s_posix_take_value(argc, argv, i, arg, usage), usage);
  } else if (strcmp(arg, "--pub") == 0) {
    opts->pub = r2s_posix_take_value(argc, argv, i, arg, usage);
    r2s_posix_check_name(arg, opts->pub, usage);
  } else if (strcmp(arg, "--sub") == 0) {
    opts->sub = r2s_posix_take_value(argc, argv, i, arg, usage);
    r2s_posix_check_name(arg, opts->sub, usage);
  } else if (strcmp(arg, "--echo") == 0) {
    opts->echo = r2s_posix_take_value(argc, argv, i, arg, usage);
    r2s_posix_check_name(arg, opts->echo, usage);
  } else if (strcmp(arg, "--log-text") == 0) {
    opts->log_text = r2s_posix_take_value(argc, argv, i, arg, usage);
    r2s_posix_check_name(arg, opts->log_text, usage);
  } else if (strcmp(arg, "--time-now") == 0) {
    opts->time_now = r2s_posix_take_value(argc, argv, i, arg, usage);
    r2s_posix_check_name(arg, opts->time_now, usage);
  } else if (strcmp(arg, "--tick-skew-ppm") == 0) {
    opts->skew_ppm = r2s_posix_take_skew(r2s_posix_take_value(argc, argv, i, arg, usage), usage);
  } else if (strcmp(arg, "--no-pub") == 0) {
    opts->pub = NULL;
  } else if (strcmp(arg, "--no-sub") == 0) {
    opts->sub = NULL;
  } else if (strcmp(arg, "--no-echo") == 0) {
    opts->echo = NULL;
  } else if (strcmp(arg, "--no-log-text") == 0) {
    opts->log_text = NULL;
  } else if (strcmp(arg, "--no-time-now") == 0) {
    opts->time_now = NULL;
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

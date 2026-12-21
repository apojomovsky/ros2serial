// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The option helpers the runtime and services posix fixtures share, and the
 * small parsing, log and sleep helpers the static fixture shares too. */
#ifndef R2S_POSIX_OPTIONS_H
#define R2S_POSIX_OPTIONS_H

#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Publish rates in Hz, from once a second to the loop's 1 ms granularity. */
#define R2S_POSIX_RATE_MIN 1u
#define R2S_POSIX_RATE_MAX 100u

/* The skew range the wire correction carries (spec/protocol.md [TIM-4]):
 * past it the host must refuse the correction, so the knob stops here. */
#define R2S_POSIX_SKEW_MIN_PPM (-20000)
#define R2S_POSIX_SKEW_MAX_PPM 20000

/* The usage printer a firmware passes in: each shape keeps its own text,
 * so the shared parsers call back instead of naming one firmware. */
typedef void (*r2s_posix_usage_fn)(FILE *out);

/* The options the three fixtures parse: the common flags plus each
 * shape's own knobs. The services shape never reads joints, tx_cap or
 * flood, the runtime shape never reads trigger, and the static shape
 * rejects renames while keeping the shared defaults and checks. */
struct r2s_posix_options
{
  const char *port;
  const char *node;
  const char *pub;
  const char *sub;
  const char *echo;
  const char *log_text;
  const char *time_now;
  const char *joints;
  int32_t skew_ppm;
  unsigned rate;
  uint16_t tx_cap;
  uint8_t log_lines;
  uint8_t flood;
  uint8_t trigger;
};

/* A firmware's flag parser: the shared flags plus its own knobs, run
 * after the usage checks. */
typedef void (*r2s_posix_parse_fn)(int argc, char **argv, struct r2s_posix_options *opts);

/// Installs every default for PORT.
/**
 * The topic names start at the compiled defaults, the rate at 10 Hz and
 * every knob off; the caller then parses over them. The port and the
 * defaults are literals or argv entries, so they outlive the firmware.
 *
 * \param[out] opts the options to fill.
 * \param[in] port the serial device, argv[1].
 */
void r2s_posix_options_init(struct r2s_posix_options *opts, const char *port);

/// Parses one common flag at *i, when arg is one.
/**
 * Handles --node, --rate, the renames and drops for pub, sub, echo,
 * log-text and time-now, --tick-skew-ppm and --log-lines, plus --help.
 * Anything else is left for the caller's own flags: --joints stays with
 * the runtime shape and --trigger with services, while the static shape
 * rejects its topic renames and drops first and delegates the rest here.
 *
 * \param[in,out] opts the options to fill.
 * \param[in] argc the argument count.
 * \param[in] argv the arguments.
 * \param[in,out] i the flag's index, advanced past its value.
 * \param[in] usage the firmware's usage printer, for errors and --help.
 * \return Nonzero when argv[*i] was a common flag.
 */
int r2s_posix_parse_common(
  struct r2s_posix_options *opts, int argc, char **argv, int *i,
  r2s_posix_usage_fn usage);

/// Takes the value following a flag.
/**
 * \param[in] argc the argument count.
 * \param[in] argv the arguments.
 * \param[in,out] i the flag's index, advanced past its value.
 * \param[in] flag the flag, named when its value is missing.
 * \param[in] usage the firmware's usage printer, for the error.
 * \return The value after the flag.
 * \pre Exits 2 with usage when the flag is last.
 */
const char * r2s_posix_take_value(
  int argc, char **argv, int *i, const char *flag,
  r2s_posix_usage_fn usage);

/// Takes a publish rate in Hz.
/**
 * \param[in] text the rate as text.
 * \param[in] usage the firmware's usage printer, for the error.
 * \return The rate, within the shared bounds.
 * \pre Exits 2 with usage when the text is not a rate in range.
 */
unsigned r2s_posix_take_rate(const char *text, r2s_posix_usage_fn usage);

/// Takes a tick skew in parts per million.
/**
 * \param[in] text the skew as text.
 * \param[in] usage the firmware's usage printer, for the error.
 * \return The skew, within the shared bounds.
 * \pre Exits 2 with usage when the text is not a skew in range.
 */
int32_t r2s_posix_take_skew(const char *text, r2s_posix_usage_fn usage);

/// Refuses an empty topic or node name.
/**
 * \param[in] flag the flag, named when the name is empty.
 * \param[in] name the name to check.
 * \param[in] usage the firmware's usage printer, for the error.
 * \pre Exits 2 with usage on an empty name.
 */
void r2s_posix_check_name(const char *flag, const char *name, r2s_posix_usage_fn usage);

/// Emits one line per log level.
/**
 * The host log test reads every severity off the link. On the host the
 * flash and RAM forms emit the same bytes, so this serves the services
 * shape that used the RAM calls directly.
 */
void r2s_posix_emit_log_lines(void);

/// Sleeps about a millisecond.
/**
 * The idle loops call this instead of spinning, so an offline fixture
 * waits for the tick instead of burning the host.
 */
void r2s_posix_sleep_1ms(void);

/// Runs the common startup: options, skew and port.
/**
 * Handles the bare and --help calls, parses the flags, installs the
 * tick skew and opens the port. The usage printer names the calling
 * firmware, and the parser is its own flags over the shared ones.
 *
 * \param[out] opts the options to fill.
 * \param[in] argc the argument count.
 * \param[in] argv the arguments.
 * \param[in] usage the firmware's usage printer, for errors and --help.
 * \param[in] parse the firmware's flag parser, over the shared one.
 * \pre Exits 0 on --help, 2 on bad flags or no port, 1 when the port fails.
 */
void r2s_posix_startup(
  struct r2s_posix_options *opts, int argc, char **argv,
  r2s_posix_usage_fn usage, r2s_posix_parse_fn parse);

#ifdef __cplusplus
}
#endif

#endif

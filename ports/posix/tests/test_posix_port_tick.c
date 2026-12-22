// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Port tick checks: monotonic, live, at 1 MHz and pinned to CLOCK_MONOTONIC.
 * The rate check reads the same clock the port uses, so it cannot tell which
 * clock that is. The link-time wrap below sees every clock_gettime call the
 * port makes and fails the test unless each one names CLOCK_MONOTONIC, so a
 * port moved to CLOCK_REALTIME fails even though its rate still matches. The
 * sub-millisecond check pins the quantum the sync scenario judges: a whole
 * millisecond offset moves about a thousand ticks, so the stamp resolves
 * well under the 1 ms bound. */
#define _POSIX_C_SOURCE 200809L

#include <stdint.h>
#include <stdio.h>
#include <time.h>

#include "r2s/r2s_port.h"
#include "r2s_posix_port.h"

/* Counts of the clock IDs the port requested, through the link-time wrap
 * (LINKER:--wrap=clock_gettime in CMakeLists). The helpers below call the
 * real function directly, so only the port's requests land here. */
static unsigned long s_monotonic_calls;
static unsigned long s_other_calls;

int __real_clock_gettime(clockid_t clk_id, struct timespec *tp);
int __wrap_clock_gettime(clockid_t clk_id, struct timespec *tp);

/* The wrap's offset in microseconds: the checks below move the clock by
 * exact amounts instead of sleeping through real time. Microseconds keep
 * the sub-millisecond check exact; a millisecond offset would hide the
 * quantum this test pins. */
long r2s_test_clock_offset_us;

int __wrap_clock_gettime(clockid_t clk_id, struct timespec *tp)
{
  long carry;

  if (clk_id == CLOCK_MONOTONIC) {
    s_monotonic_calls++;
  } else {
    s_other_calls++;
  }
  if (__real_clock_gettime(clk_id, tp) != 0) {
    return -1;
  }
  if (r2s_test_clock_offset_us == 0L) {
    return 0;
  }
  tp->tv_sec += r2s_test_clock_offset_us / 1000000L;
  carry = r2s_test_clock_offset_us % 1000000L;
  tp->tv_nsec += carry * 1000L;
  if (tp->tv_nsec >= 1000000000L) {
    tp->tv_sec += 1;
    tp->tv_nsec -= 1000000000L;
  }
  if (tp->tv_nsec < 0L) {
    tp->tv_sec -= 1;
    tp->tv_nsec += 1000000000L;
  }
  return 0;
}

/* A skewed tick still advances monotonically, scaled by the skew: a fake
 * second reads 1010000 ticks at +10000 ppm and 980000 at -20000 ppm. The
 * band is the old check's wall-clock slop in the new unit: a millisecond
 * quantum moved -1/+2 ticks, so a microsecond one moves -1000/+2000. */
static int check_skew(void)
{
  static const struct
  {
    int32_t ppm;
    uint32_t want;
  } cases[] = {{10000, 1010000u}, {-20000, 980000u}, {0, 1000000u}};
  size_t i;

  for (i = 0u; i < sizeof cases / sizeof cases[0]; i++) {
    uint32_t before;
    uint32_t after;
    uint32_t span;

    r2s_posix_set_tick_skew_ppm(cases[i].ppm);
    before = r2s_port_tick();
    r2s_test_clock_offset_us += 1000000L;
    after = r2s_port_tick();
    span = after - before;
    if (span < cases[i].want - 1000u || span > cases[i].want + 2000u) {
      fprintf(stderr, "skew %ld ppm moved %lu ticks in one fake second, want %lu\n",
        (long)cases[i].ppm,
        (unsigned long)span, (unsigned long)cases[i].want);
      return 1;
    }
  }
  return 0;
}

/* A sub-millisecond clock move still moves the tick: half a fake
 * millisecond reads about 500 ticks, which a 1 ms quantum would round
 * to 0 or 1000. */
static int check_sub_ms(void)
{
  uint32_t before;
  uint32_t after;
  uint32_t span;

  r2s_posix_set_tick_skew_ppm(0);
  before = r2s_port_tick();
  r2s_test_clock_offset_us += 500L;
  after = r2s_port_tick();
  span = after - before;
  if (span < 400u || span > 600u) {
    fprintf(stderr, "half a fake millisecond moved %lu ticks, want about 500\n",
      (unsigned long)span);
    return 1;
  }
  return 0;
}

#define SAMPLES 100000u

static void sleep_ms(long ms)
{
  const struct timespec req = {ms / 1000L, (ms % 1000L) * 1000000L};

  (void)nanosleep(&req, NULL);
}

/* Wall time from CLOCK_MONOTONIC through the real call, so these reads never
 * touch the wrap counters: only the port's requests land there. Microseconds
 * keep the 1 MHz rate check exact; whole milliseconds would quantize the
 * 200 ms window the way the old port quantized its tick. */
static uint64_t wall_us(void)
{
  struct timespec now;

  (void)__real_clock_gettime(CLOCK_MONOTONIC, &now);
  return (uint64_t)now.tv_sec * 1000000u + (uint64_t)(now.tv_nsec / 1000L);
}

static int check_monotonic(void)
{
  uint32_t prev = r2s_port_tick();
  uint32_t i;

  for (i = 0u; i < SAMPLES; i++) {
    uint32_t now = r2s_port_tick();

    if (now < prev) {
      fprintf(stderr, "tick went back from %lu to %lu\n", (unsigned long)prev, (unsigned long)now);
      return 1;
    }
    prev = now;
  }
  return 0;
}

/* Fails unless the port read CLOCK_MONOTONIC for every tick and nothing else.
 * A port moved to another clock keeps the 1:1 rate above, so only this check
 * pins the source. */
static int check_clock_source(unsigned long mono_base, unsigned long other_base)
{
  if (s_monotonic_calls == mono_base) {
    fprintf(stderr, "tick never read CLOCK_MONOTONIC\n");
    return 1;
  }
  if (s_other_calls != other_base) {
    fprintf(stderr, "tick read a clock other than CLOCK_MONOTONIC\n");
    return 1;
  }
  return 0;
}

int main(void)
{
  uint32_t before;
  uint32_t after;
  uint64_t wall_before;
  uint64_t wall_after;
  uint64_t elapsed;
  uint64_t span;
  unsigned long mono_base = s_monotonic_calls;
  unsigned long other_base = s_other_calls;
  if (check_monotonic() != 0) {
    return 1;
  }
  before = r2s_port_tick();
  sleep_ms(5L);
  after = r2s_port_tick();
  if (after <= before) {
    fprintf(stderr, "tick did not advance in 5 ms\n");
    return 1;
  }
  wall_before = wall_us();
  before = r2s_port_tick();
  sleep_ms(200L);
  wall_after = wall_us();
  after = r2s_port_tick();
  elapsed = wall_after - wall_before;
  span = (uint64_t)(after - before);
  if (elapsed < 100000u) {
    fprintf(stderr, "wall clock did not advance\n");
    return 1;
  }
  if (span * 5u < elapsed * 4u || span * 5u > elapsed * 6u) {
    fprintf(stderr, "tick moved %lu in %lu us, want a 1:1 ratio\n", (unsigned long)span,
      (unsigned long)elapsed);
    return 1;
  }
  if (check_skew() != 0) {
    return 1;
  }
  if (check_sub_ms() != 0) {
    return 1;
  }
  if (check_clock_source(mono_base, other_base) != 0) {
    return 1;
  }
  printf("tick ok: monotonic, live, 1 MHz, CLOCK_MONOTONIC\n");
  return 0;
}

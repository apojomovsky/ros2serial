#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and run the CH32V glue's host test, once per part: the port
# contract against fake registers, plus the shared handshake conformance
# through the core, compiled with the host C compiler. Each leg defines
# the part the matching firmware build defines, with CH32V003FUN_BASE so
# the vendored ch32fun headers expose the register map on the host, and
# the port redirects those bases at the fakes. Builds go under
# R2S_BUILD_DIR, so the tree stays clean. Usage: run.sh [--build-only]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/ports/ch32v
# One lock for the ch32v build directory, held for the entire run: a direct
# run and a suite run of one tree must not write the same binary at once.
if [ -z "${R2S_CH32V_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_CH32V_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/ports/ch32v/run.sh" "$@"
fi
mkdir -p "$build" || exit 1

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: ports/ch32v/run.sh [--build-only]" >&2; exit 2; }

cc=${CC:-gcc}
# Both first-release parts run the same contract: the V002 leg uses the
# 00x family header the V002 firmware builds against. Dropping a leg here
# drops that part's contract run, and the budgets gate holds the matching
# firmware build, so a dropped V002 fails CI either way.
parts="CH32V003 CH32V002"
# The port feeds the core's receive ring from its USART1 interrupt, so the
# host test builds the ring with the same switch the firmware build carries,
# plus R2S_TESTING for the ring reset. The handshake conformance runs through
# the whole core except its aggregate test reset, which a binary that runs
# the handshake once never needs. The vendor header uses GNU asm and
# anonymous unions, so the host test compiles in the GNU dialect.
cores=()
for src in "$root"/core/src/*.c; do
  case "$src" in */test_reset.c) continue ;; esac
  cores+=("$src")
done
status=0
for part in $parts; do
  lower=$(echo "$part" | tr '[:upper:]' '[:lower:]')
  defines=(-D"$part" -DCH32V003FUN_BASE)
  # The V002 firmware builds with the family define beside the part one,
  # the way ch32fun.mk passes both, so its host leg does the same.
  [ "$part" = CH32V002 ] && defines+=(-DCH32V00x=1)
  # Every leg runs even when an earlier one fails, so one red leg never
  # hides another's signal.
  # shellcheck disable=SC2086 # defines holds several flags.
  if ! "$cc" -std=gnu11 -Werror -Wall -Wextra -Wconversion -Wshadow \
    -Wstrict-prototypes -Wmissing-prototypes -Wundef \
    -DR2S_CH32V_HOST_TEST -DR2S_WITH_RX_RING -DR2S_TESTING \
    -DR2S_MAX_FRAME=512 "${defines[@]}" \
    -I"$root/ports/ch32v" \
    -I"$root/ports/ch32v/ch32fun" \
    -I"$root/core/include" \
    -I"$root/ports/common/tests" \
    "$root/ports/ch32v/r2s_ch32v_port.c" \
    "${cores[@]}" \
    "$root/ports/ch32v/tests/test_ch32v_port.c" \
    -o "$build/test_ch32v_port_$lower"; then
    status=1
    continue
  fi
  if [ "$build_only" -eq 0 ] && ! "$build/test_ch32v_port_$lower"; then
    status=1
  fi
done
exit "$status"

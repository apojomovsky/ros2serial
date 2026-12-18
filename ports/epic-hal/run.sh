#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and run the PIC18F4550 glue's host test: the port contract against
# fake SFRs, plus the shared handshake conformance through the core,
# compiled with the host C compiler. Builds go under
# R2S_BUILD_DIR, so the tree stays clean. Usage: run.sh [--build-only]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/ports/epic-hal
# One lock for the epic-hal build directory, held for the entire run: a
# direct run and a suite run of one tree must not write the same binary.
if [ -z "${R2S_EPIC_HAL_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_EPIC_HAL_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/ports/epic-hal/run.sh" "$@"
fi
mkdir -p "$build" || exit 1

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: ports/epic-hal/run.sh [--build-only]" >&2; exit 2; }

cc=${CC:-gcc}
warn="-std=c99 -Werror -Wall -Wextra -Wconversion -Wshadow -Wstrict-prototypes -Wmissing-prototypes -Wundef"
# The suite builds the glue at the default tick rate, and the simulator
# compiles it at 1 MHz to match its vector, so both are built and run here:
# a rate the tests never compile is a rate nothing checks.
# The core the handshake conformance in the contract test runs through,
# without its host test reset: the binary runs the handshake once, so no
# reset is needed.
cores=()
for src in "$root"/core/src/*.c; do
  case "$src" in */test_reset.c) continue ;; esac
  cores+=("$src")
done
for rate in 1000 1000000; do
  # shellcheck disable=SC2086
  "$cc" $warn \
    -DR2S_PIC18F4550_HOST_TEST -DR2S_TICK_HZ="$rate" \
    -DR2S_MAX_FRAME=512 -DR2S_TESTING \
    -I"$root/ports/epic-hal" \
    -I"$root/core/include" \
    -I"$root/ports/common/tests" \
    "$root/ports/epic-hal/r2s_pic18f4550_port.c" \
    "${cores[@]}" \
    "$root/ports/epic-hal/tests/test_pic18f4550_port.c" \
    -o "$build/test_pic18f4550_port_$rate" || exit 1
  # The transmit path through the core's encoder: a frame the tx module
  # opens must reach the fake transmit register whole.
  # shellcheck disable=SC2086
  "$cc" $warn \
    -DR2S_PIC18F4550_HOST_TEST -DR2S_TICK_HZ="$rate" \
    -DR2S_MAX_FRAME=512 -DR2S_TESTING \
    -I"$root/ports/epic-hal" \
    -I"$root/core/include" \
    "$root/ports/epic-hal/r2s_pic18f4550_port.c" \
    "$root/core/src/tx.c" \
    "$root/core/src/crc.c" \
    "$root/core/src/rcobs.c" \
    "$root/core/src/varint.c" \
    "$root/ports/epic-hal/tests/test_pic18f4550_tx_path.c" \
    -o "$build/test_pic18f4550_tx_path_$rate" || exit 1
  # The boot HELLO through the whole core: r2s_init() puts the flush
  # delimiter and one complete HELLO on the fake transmit register.
  cores=()
  for src in "$root"/core/src/*.c; do
    case "$src" in */test_reset.c) continue ;; esac
    cores+=("$src")
  done
  # shellcheck disable=SC2086
  "$cc" $warn \
    -DR2S_PIC18F4550_HOST_TEST -DR2S_TICK_HZ="$rate" \
    -DR2S_MAX_FRAME=512 -DR2S_TESTING \
    -I"$root/ports/epic-hal" \
    -I"$root/core/include" \
    "$root/ports/epic-hal/r2s_pic18f4550_port.c" \
    "${cores[@]}" \
    "$root/ports/epic-hal/tests/test_pic18f4550_hello.c" \
    -o "$build/test_pic18f4550_hello_$rate" || exit 1
done
[ "$build_only" = 1 ] && exit 0
for rate in 1000 1000000; do
  "$build/test_pic18f4550_port_$rate" || exit 1
  "$build/test_pic18f4550_tx_path_$rate" || exit 1
  "$build/test_pic18f4550_hello_$rate" || exit 1
done

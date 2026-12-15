#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and run the Blue Pill glue's host test: the port contract against
# fake registers, plus the shared handshake conformance through the core,
# compiled with the host C compiler. Builds go under
# R2S_BUILD_DIR, so the tree stays clean. Usage: run.sh [--build-only]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/ports/stm32
# One lock for the stm32 build directory, held for the entire run: a direct
# run and a suite run of one tree must not write the same binary at once.
if [ -z "${R2S_STM32_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_STM32_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/ports/stm32/run.sh" "$@"
fi
mkdir -p "$build" || exit 1

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: ports/stm32/run.sh [--build-only]" >&2; exit 2; }

cc=${CC:-gcc}
# The port feeds the core's receive ring from its USART1 interrupt, so the
# host test builds the ring with the same switch the firmware build carries,
# plus R2S_TESTING for the ring reset. The handshake conformance runs through
# the whole core except its aggregate test reset, which a binary that runs
# the handshake once never needs.
cores=()
for src in "$root"/core/src/*.c; do
  case "$src" in */test_reset.c) continue ;; esac
  cores+=("$src")
done
"$cc" -std=c99 -Werror -Wall -Wextra -Wconversion -Wshadow \
  -Wstrict-prototypes -Wmissing-prototypes -Wundef \
  -DR2S_STM32_HOST_TEST -DR2S_WITH_RX_RING -DR2S_TESTING \
  -DR2S_MAX_FRAME=512 \
  -I"$root/ports/stm32" \
  -I"$root/ports/common" \
  -I"$root/core/include" \
  -I"$root/ports/common/tests" \
  "$root/ports/stm32/r2s_bluepill.c" \
  "${cores[@]}" \
  "$root/ports/stm32/tests/test_stm32_port.c" \
  -o "$build/test_stm32_port" || exit 1
[ "$build_only" = 1 ] && exit 0
"$build/test_stm32_port" || exit 1

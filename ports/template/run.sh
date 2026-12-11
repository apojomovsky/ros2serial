#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and run this directory's host test: the port contract against
# fake registers, plus the shared handshake conformance through the core,
# compiled with the host C compiler. Every path derives from this
# script's location, so a renamed copy tests itself under its own name.
# Builds go under R2S_BUILD_DIR, so the tree stays clean.
# Usage: run.sh [--build-only]
set -uo pipefail
port_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
port=$(basename "$port_dir")
port_upper=$(echo "$port" | tr '[:lower:]' '[:upper:]')
root=$(cd "$port_dir/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/ports/$port
self="ports/$port/run.sh"
# One lock for the port build directory, held for the entire run: a direct
# run and a suite run of one tree must not write the same binary at once.
lock_var="R2S_${port_upper}_LOCKED"
if [ -z "${!lock_var:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env "$lock_var=1" bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$port_dir/run.sh" "$@"
fi
mkdir -p "$build" || exit 1

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: $self [--build-only]" >&2; exit 2; }

cc=${CC:-gcc}
# The port feeds the core's receive ring from its RX interrupt, so the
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
  "-DR2S_${port_upper}_HOST_TEST" -DR2S_WITH_RX_RING -DR2S_TESTING \
  -DR2S_MAX_FRAME=512 \
  -I"$port_dir" \
  -I"$root/core/include" \
  -I"$root/ports/common/tests" \
  "$port_dir/r2s_${port}_port.c" \
  "${cores[@]}" \
  "$port_dir/tests/test_${port}_port.c" \
  -o "$build/test_${port}_port" || exit 1
[ "$build_only" = 1 ] && exit 0
"$build/test_${port}_port" || exit 1

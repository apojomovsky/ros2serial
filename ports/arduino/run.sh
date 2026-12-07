#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and run the Arduino glue's host test: the port contract against stub
# streams, plus the shared handshake conformance through the core, compiled
# with the host C++ compiler. Builds go under R2S_BUILD_DIR,
# so the tree stays clean. Usage: run.sh [--build-only]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/ports/arduino
# One lock for the arduino build directory, held for the entire run: a direct
# run and a suite run of one tree must not write the same binary at once.
if [ -z "${R2S_ARDUINO_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_ARDUINO_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/ports/arduino/run.sh" "$@"
fi
mkdir -p "$build" || exit 1

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: ports/arduino/run.sh [--build-only]" >&2; exit 2; }

cxx=${CXX:-g++}
cc=${CC:-gcc}
# The core the handshake conformance runs through, compiled as C: the C++
# command below would compile it as C++, which the C99 sources are not.
# The host test reset is left out: each binary runs the handshake once.
core_objs=()
for src in "$root"/core/src/*.c; do
  case "$src" in */test_reset.c) continue ;; esac
  obj="$build/core_$(basename "$src" .c).o"
  "$cc" -std=c99 -Werror -Wall -Wextra -Wconversion -Wshadow \
    -Wstrict-prototypes -Wmissing-prototypes -Wundef \
    -DR2S_MAX_FRAME=512 \
    -I"$root/core/include" \
    -c "$src" -o "$obj" || exit 1
  core_objs+=("$obj")
done
# The byte path the AVR builds ship, then the buffered path the ESP32
# build enables: the same test binary, with R2S_ARDUINO_RX_BUFFERED
# selecting the chunk refill the host test counts.
"$cxx" -std=c++17 -Werror -Wall -Wextra -Wconversion -Wshadow \
  -DR2S_TESTING -DR2S_TEST_TX_CAP=16 -DR2S_MAX_FRAME=512 \
  -I"$root/ports/arduino/tests/stubs" \
  -I"$root/ports/arduino" \
  -I"$root/core/include" \
  -I"$root/ports/common/tests" \
  "$root/ports/arduino/r2s_arduino_port.cpp" \
  "$root/ports/arduino/tests/test_arduino_port.cpp" \
  "$root/ports/arduino/tests/stubs/Arduino.cpp" \
  "${core_objs[@]}" \
  -o "$build/test_arduino_port" || exit 1
"$cxx" -std=c++17 -Werror -Wall -Wextra -Wconversion -Wshadow \
  -DR2S_TESTING -DR2S_TEST_TX_CAP=16 -DR2S_MAX_FRAME=512 -DR2S_ARDUINO_RX_BUFFERED \
  -I"$root/ports/arduino/tests/stubs" \
  -I"$root/ports/arduino" \
  -I"$root/core/include" \
  -I"$root/ports/common/tests" \
  "$root/ports/arduino/r2s_arduino_port.cpp" \
  "$root/ports/arduino/tests/test_arduino_port.cpp" \
  "$root/ports/arduino/tests/stubs/Arduino.cpp" \
  "${core_objs[@]}" \
  -o "$build/test_arduino_port_buffered" || exit 1
# A third binary proves the chunk macro works at a non-default size: the
# same test binary, with count assertions scaling through TEST_RX_CHUNK.
"$cxx" -std=c++17 -Werror -Wall -Wextra -Wconversion -Wshadow \
  -DR2S_TESTING -DR2S_TEST_TX_CAP=16 -DR2S_MAX_FRAME=512 -DR2S_ARDUINO_RX_BUFFERED \
  -DR2S_ARDUINO_RX_CHUNK=8 \
  -I"$root/ports/arduino/tests/stubs" \
  -I"$root/ports/arduino" \
  -I"$root/core/include" \
  -I"$root/ports/common/tests" \
  "$root/ports/arduino/r2s_arduino_port.cpp" \
  "$root/ports/arduino/tests/test_arduino_port.cpp" \
  "$root/ports/arduino/tests/stubs/Arduino.cpp" \
  "${core_objs[@]}" \
  -o "$build/test_arduino_port_smallchunk" || exit 1
[ "$build_only" = 1 ] && exit 0
"$build/test_arduino_port" || exit 1
"$build/test_arduino_port_buffered" || exit 1
"$build/test_arduino_port_smallchunk" || exit 1

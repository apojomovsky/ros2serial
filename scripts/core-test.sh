#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and test the core on the host in each configuration CI checks: gcc,
# clang, gcc -m32, clang with ASan and UBSan, and gcc with coverage held to the
# floors in docs/01-testing.md, section 6. Builds go under R2S_BUILD_DIR.
# Usage: core-test.sh [--build-only] [CONFIG...]   (default: every config)
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/core
all=(gcc clang gcc-m32 sanitize coverage)
LINE_FLOOR=95
BRANCH_FLOOR=90

# One lock for the whole core build directory, held for the entire run.
if [ -z "${R2S_CORE_LOCKED:-}" ]; then
  mkdir -p "$build"
  exec env R2S_CORE_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/scripts/core-test.sh" "$@"
fi

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
configs=("$@")
[ "${#configs[@]}" -gt 0 ] || configs=("${all[@]}")

flags() {
  case $1 in
    # Optimized builds, as on the targets, so the warnings that need the
    # optimizer's analysis fire too; the instrumented builds stay at -O0.
    # R2S_WERROR=ON keeps our own builds strict; the farm proves the default.
    gcc) echo "-DCMAKE_C_COMPILER=gcc -DCMAKE_BUILD_TYPE=MinSizeRel -DR2S_WERROR=ON" ;;
    clang) echo "-DCMAKE_C_COMPILER=clang -DCMAKE_BUILD_TYPE=Release -DR2S_WERROR=ON" ;;
    gcc-m32) echo "-DCMAKE_C_COMPILER=gcc -DCMAKE_C_FLAGS=-m32 -DCMAKE_CXX_FLAGS=-m32 -DCMAKE_BUILD_TYPE=Debug -DR2S_WERROR=ON" ;;
    sanitize) echo "-DCMAKE_C_COMPILER=clang -DR2S_SANITIZE=ON -DCMAKE_BUILD_TYPE=Debug -DR2S_WERROR=ON" ;;
    coverage) echo "-DCMAKE_C_COMPILER=gcc -DR2S_COVERAGE=ON -DCMAKE_BUILD_TYPE=Debug -DR2S_WERROR=ON" ;;
    *) return 1 ;;
  esac
}

coverage_report() {
  local dir=$1
  gcovr --root "$root" --filter 'core/src/' --object-directory "$dir" \
    --txt-metric branch --print-summary --exclude-unreachable-branches \
    --exclude-throw-branches \
    --fail-under-line "$LINE_FLOOR" --fail-under-branch "$BRANCH_FLOOR" "$dir"
}

run_config() {
  local name=$1 dir="$build/$1" args
  args=$(flags "$name") || { echo "unknown configuration $name; known: ${all[*]}"; return 2; }
  # The project's interpreter (scripts/r2s-python.sh), named explicitly so
  # a newer user install without the project's modules never shadows the
  # configure step. R2S_PYTHON_EXECUTABLE overrides the helper.
  r2s_python=${R2S_PYTHON_EXECUTABLE:-}
  [ -n "$r2s_python" ] || r2s_python=$(bash "$root/scripts/r2s-python.sh") || return 1
  if [ "$name" = gcc-m32 ] && [ "$(uname -m)" != x86_64 ]; then
    echo "SKIPPED: -m32 needs an x86_64 host (this is $(uname -m)); CI runs it"
    return 0
  fi
  # shellcheck disable=SC2086 # args holds several -D options.
  # A coverage build starts empty: notes left by a deleted source make gcovr abort.
  if [ "$name" = coverage ]; then rm -rf "$dir"; fi
  cmake -S core -B "$dir" -G Ninja -DPython3_EXECUTABLE="$r2s_python" $args >"$dir.configure.log" 2>&1 \
    || { cat "$dir.configure.log"; return 1; }
  cmake --build "$dir" || return 1
  [ "$build_only" = 1 ] && return 0
  ctest --test-dir "$dir" --output-on-failure --schedule-random || return 1
  if [ "$name" = coverage ]; then coverage_report "$dir" || return 1; fi
}

failed=()
ran_gcc=0
for c in "${configs[@]}"; do
  echo "-- core: $c"
  if run_config "$c"; then
    echo "-- core: $c ok"
    [ "$c" = gcc ] && ran_gcc=1
  else
    echo "-- core: $c FAILED"
    failed+=("$c")
  fi
done
# The wrap leg reruns the gcc host tests with the fake clock starting 256
# ticks below the 32-bit wrap, so a timer written as an absolute comparison
# fails here while the unsigned-difference timers the core uses stay green.
# An explicit R2S_FAKE_TICK_BASE narrows the run to that base instead.
if [ "$build_only" = 0 ] && [ "$ran_gcc" = 1 ]; then
  echo "-- core: wrap"
  if R2S_FAKE_TICK_BASE=${R2S_FAKE_TICK_BASE:-0xFFFFFF00} \
      ctest --test-dir "$build/gcc" --output-on-failure --schedule-random; then
    echo "-- core: wrap ok"
  else
    echo "-- core: wrap FAILED"
    failed+=("wrap")
  fi
fi
# The posix port's contract tests run once, under the default compiler: they
# prove the firmware the end-to-end tests launch, not another core build.
if [ "$build_only" = 0 ]; then
  echo "-- core: posix"
  if bash "$root/ports/posix/run.sh"; then
    echo "-- core: posix ok"
  else
    echo "-- core: posix FAILED"
    failed+=("posix")
  fi
  echo "-- core: arduino"
  if bash "$root/ports/arduino/run.sh"; then
    echo "-- core: arduino ok"
  else
    echo "-- core: arduino FAILED"
    failed+=("arduino")
  fi
  echo "-- core: ch32v"
  if bash "$root/ports/ch32v/run.sh"; then
    echo "-- core: ch32v ok"
  else
    echo "-- core: ch32v FAILED"
    failed+=("ch32v")
  fi
  echo "-- core: stm32"
  if bash "$root/ports/stm32/run.sh"; then
    echo "-- core: stm32 ok"
  else
    echo "-- core: stm32 FAILED"
    failed+=("stm32")
  fi
  echo "-- core: rp2040"
  if bash "$root/ports/rp2040/run.sh"; then
    echo "-- core: rp2040 ok"
  else
    echo "-- core: rp2040 FAILED"
    failed+=("rp2040")
  fi
  echo "-- core: epic-hal"
  if bash "$root/ports/epic-hal/run.sh"; then
    echo "-- core: epic-hal ok"
  else
    echo "-- core: epic-hal FAILED"
    failed+=("epic-hal")
  fi
  echo "-- core: template-build"
  if bash "$root/ports/template/build.sh"; then
    echo "-- core: template-build ok"
  else
    echo "-- core: template-build FAILED"
    failed+=("template-build")
  fi
  echo "-- core: template"
  if bash "$root/ports/template/run.sh"; then
    echo "-- core: template ok"
  else
    echo "-- core: template FAILED"
    failed+=("template")
  fi
  echo "-- core: avr-flash"
  if bash "$root/core/tests/avr/check.sh"; then
    echo "-- core: avr-flash ok"
  else
    echo "-- core: avr-flash FAILED"
    failed+=("avr-flash")
  fi
fi
if [ "${#failed[@]}" -gt 0 ]; then
  echo "core configurations failed: ${failed[*]}"
  exit 1
fi

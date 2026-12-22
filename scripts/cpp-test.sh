#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and test the C++ layer on the host in each configuration CI checks:
# gcc at -O0 and -Os under C++11 and C++17, clang optimized, clang with
# the sanitizers, and gcc with coverage held to the floors in
# docs/01-testing.md, section 6. The -O0 legs use the Debug build type and
# the -Os legs the MinSizeRel one, so the names name the optimization the
# suite runs at. Builds go under R2S_BUILD_DIR.
# Usage: cpp-test.sh [--build-only] [CONFIG...]   (default: every config)
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/cpp
all=(gcc11-O0 gcc11-Os gcc17-O0 gcc17-Os clang sanitize coverage)
LINE_FLOOR=90
BRANCH_FLOOR=85

# One lock for the whole cpp build directory, held for the entire run.
if [ -z "${R2S_CPP_LOCKED:-}" ]; then
  mkdir -p "$build"
  exec env R2S_CPP_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/scripts/cpp-test.sh" "$@"
fi

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
configs=("$@")
[ "${#configs[@]}" -gt 0 ] || configs=("${all[@]}")

flags() {
  case $1 in
    # R2S_WERROR=ON keeps our own builds strict; the farm proves the default.
    gcc11-O0) echo "-DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Debug -DR2S_CXX_STANDARD=11 -DCMAKE_C_FLAGS=-O0 -DCMAKE_CXX_FLAGS=-O0 -DR2S_WERROR=ON" ;;
    gcc11-Os) echo "-DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=MinSizeRel -DR2S_CXX_STANDARD=11 -DCMAKE_C_FLAGS=-Os -DCMAKE_CXX_FLAGS=-Os -DR2S_WERROR=ON" ;;
    gcc17-O0) echo "-DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Debug -DR2S_CXX_STANDARD=17 -DCMAKE_C_FLAGS=-O0 -DCMAKE_CXX_FLAGS=-O0 -DR2S_WERROR=ON" ;;
    gcc17-Os) echo "-DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=MinSizeRel -DR2S_CXX_STANDARD=17 -DCMAKE_C_FLAGS=-Os -DCMAKE_CXX_FLAGS=-Os -DR2S_WERROR=ON" ;;
    clang) echo "-DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_BUILD_TYPE=Release -DR2S_WERROR=ON" ;;
    sanitize) echo "-DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ -DR2S_SANITIZE=ON -DCMAKE_BUILD_TYPE=Debug -DR2S_WERROR=ON" ;;
    coverage) echo "-DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DR2S_COVERAGE=ON -DCMAKE_BUILD_TYPE=Debug -DR2S_WERROR=ON" ;;
    *) return 1 ;;
  esac
}

coverage_report() {
  local dir=$1
  gcovr --root "$root" --filter 'cpp/src/' --filter 'cpp/include/' --object-directory "$dir" \
    --txt-metric branch --print-summary --exclude-unreachable-branches \
    --exclude-throw-branches --exclude '.*/CMakeFiles/.*' \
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
  # A coverage build starts empty: notes left by a deleted source make gcovr abort.
  if [ "$name" = coverage ]; then rm -rf "$dir"; fi
  # shellcheck disable=SC2086 # args holds several -D options.
  cmake -S cpp -B "$dir" -G Ninja -DPython3_EXECUTABLE="$r2s_python" $args >"$dir.configure.log" 2>&1 \
    || { cat "$dir.configure.log"; return 1; }
  cmake --build "$dir" || return 1
  [ "$build_only" = 1 ] && return 0
  ctest --test-dir "$dir" --output-on-failure --schedule-random || return 1
  if [ "$name" = coverage ]; then coverage_report "$dir" || return 1; fi
}

failed=()
for c in "${configs[@]}"; do
  echo "-- cpp: $c"
  if run_config "$c"; then
    echo "-- cpp: $c ok"
  else
    echo "-- cpp: $c FAILED"
    failed+=("$c")
  fi
done
# The headers the board compiles are checked with the toolchain that
# builds them, so a change only the AVR compiler rejects fails here.
if [ "$build_only" = 0 ]; then
  echo "-- cpp: avr-syntax"
  if bash "$root/cpp/tests/avr-syntax.sh"; then
    echo "-- cpp: avr-syntax ok"
  else
    echo "-- cpp: avr-syntax FAILED"
    failed+=("avr-syntax")
  fi
fi
if [ "${#failed[@]}" -gt 0 ]; then
  echo "cpp configurations failed: ${failed[*]}"
  exit 1
fi

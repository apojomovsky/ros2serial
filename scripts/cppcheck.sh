#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# cppcheck on the core, its tests, the test support and the hand-written
# port sources. Part of the LINT section of the suite and of make
# check-warnings.
#
# One run per shipped core configuration (full, minimal and services-only,
# as core/tests/CMakeLists.txt builds them): a single -D set leaves the
# code behind R2S_WITH_PARAMS, R2S_WITH_SERVICES and R2S_WITH_ACTIONS
# unanalysed. The full set is read from core/features.env, which the host
# build and the fuzz build share; the reduced sets drop the macros their
# core/tests/CMakeLists.txt library drops behind -U, so each run analyses
# the code its library builds.
#
# Vendored code is not checked. The r2s_generated pairs stay out: the
# generator owns their bytes and its golden snapshots pin them, so a
# finding there belongs to the emitter, never to the output. The vendored
# ch32fun copy stays out the same way: the drift gate pins its bytes.
# R2S_CPPCHECK_EXTRA names extra paths to check with every run; the
# must-fail test points it at its fixture.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
command -v cppcheck >/dev/null 2>&1 || { echo "cppcheck not found: run it in the dev image"; exit 1; }

# shellcheck disable=SC2054 # cppcheck takes its checks as one comma-separated flag.
flags=(--quiet --error-exitcode=1 --std=c99 --enable=warning,style,portability,performance
  --inline-suppr --suppress=missingIncludeSystem)
# The firmware sources include their generated header, whose own frame floor
# fires under the shared test frame: that floor is the generator's contract
# with the firmware build, not a finding in the hand-written sources.
flags+=(--suppress=preprocessorErrorDirective:ports/posix/src/r2s_generated.h)
includes=(-I core/include -I core/tests/support -I core/tests/vendor/unity
  -I ports/common -I ports/posix/src)
core=(core/src core/include core/tests)
ports=()
while IFS= read -r path; do
  ports+=("$path")
done < <(find ports -name '*.c' ! -name 'r2s_generated.c' ! -path 'ports/ch32v/ch32fun/*' | sort)
extra=()
if [ -n "${R2S_CPPCHECK_EXTRA:-}" ]; then
  read -ra extra <<<"$R2S_CPPCHECK_EXTRA"
fi

# The full flag set is shared with the host build and the fuzz build, so a
# macro added there is analysed here without touching this script.
full=()
while IFS='=' read -r name value; do
  case "$name" in '' | '#'*) continue ;; esac
  if [ "$value" = 1 ]; then
    full+=("-D$name")
  else
    full+=("-D$name=$value")
  fi
done <"$root/core/features.env"
[ "${#full[@]}" -gt 0 ] || { echo "core/features.env holds no feature macros"; exit 1; }
# The reduced configurations drop the macros their core/tests/CMakeLists.txt
# library drops behind -U; keep these lists in sync with those flags.
# The ring seam is compiled only by the ring tests, so it stays on in every
# run; the minimal replay pins the transcript tick.
drop_minimal=" R2S_WITH_LOG R2S_WITH_TIME R2S_WITH_PARAMS R2S_WITH_SERVICES R2S_WITH_ACTIONS "
drop_services=" R2S_WITH_LOG R2S_WITH_TIME R2S_WITH_PARAMS R2S_WITH_ACTIONS "
minimal=()
services_only=()
for flag in "${full[@]}"; do
  macro=${flag#-D}
  macro=${macro%%=*}
  case "$drop_minimal" in *" $macro "*) ;; *) minimal+=("$flag") ;; esac
  case "$drop_services" in *" $macro "*) ;; *) services_only+=("$flag") ;; esac
done
ring=(-D R2S_WITH_RX_RING)
tick=(-D R2S_TICK_HZ=1000000)

status=0
for name in full minimal services-only; do
  case $name in
    full) defines=("${full[@]}" "${ring[@]}") ;;
    minimal) defines=("${minimal[@]}" "${ring[@]}" "${tick[@]}") ;;
    services-only) defines=("${services_only[@]}" "${ring[@]}") ;;
  esac
  echo "-- cppcheck: $name"
  cppcheck "${flags[@]}" "${defines[@]}" "${includes[@]}" \
    -i core/tests/vendor "${core[@]}" "${ports[@]}" "${extra[@]}" || status=1
done
exit $status

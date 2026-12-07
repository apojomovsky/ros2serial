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
# unanalysed. The flag sets follow core/CMakeLists.txt and
# core/tests/CMakeLists.txt, which stay the source of truth until the
# shared feature-flag definition lands.
#
# Vendored code is not checked. The r2s_generated pairs stay out: the
# generator owns their bytes and its golden snapshots pin them, so a
# finding there is fixed in the emitter, never in the output.
# R2S_CPPCHECK_EXTRA names extra paths to check with every run; the
# must-fail test points it at its fixture.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
command -v cppcheck >/dev/null 2>&1 || { echo "cppcheck not found: run it in the dev image"; exit 1; }

flags=(--quiet --error-exitcode=1 --std=c99 --enable=warning,style,portability,performance
  --inline-suppr --suppress=missingIncludeSystem)
includes=(-I core/include -I core/tests/support -I core/tests/vendor/unity
  -I ports/common -I ports/posix/src)
core=(core/src core/include core/tests)
ports=()
while IFS= read -r path; do
  ports+=("$path")
done < <(find ports -name '*.c' ! -name 'r2s_generated.c' | sort)
extra=()
if [ -n "${R2S_CPPCHECK_EXTRA:-}" ]; then
  # shellcheck disable=SC2086 # the extra paths arrive space-separated.
  extra=($R2S_CPPCHECK_EXTRA)
fi

common=(-D R2S_TESTING -D R2S_WITH_RX_RING -D R2S_MAX_FRAME=512
  -D R2S_WITH_CODEC -D R2S_MAX_NEST=2 -D R2S_MAX_LINKS=4)
full=(-D R2S_WITH_LOG -D R2S_WITH_TIME -D R2S_WITH_PARAMS
  -D R2S_WITH_SERVICES -D R2S_WITH_ACTIONS)
minimal=(-D R2S_TICK_HZ=1000000)
services_only=(-D R2S_WITH_SERVICES)

status=0
for name in full minimal services-only; do
  case $name in
    full) defines=("${common[@]}" "${full[@]}") ;;
    minimal) defines=("${common[@]}" "${minimal[@]}") ;;
    services-only) defines=("${common[@]}" "${services_only[@]}") ;;
  esac
  echo "-- cppcheck: $name"
  cppcheck "${flags[@]}" "${defines[@]}" "${includes[@]}" \
    -i core/tests/vendor "${core[@]}" "${ports[@]}" "${extra[@]}" || status=1
done
exit $status

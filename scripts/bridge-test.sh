#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build and test every bridge package in the ROS environment the caller runs
# in: the dev image locally, the pinned distro container in CI. The
# workspace lives under the shared build directory, outside the checkout.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
command -v colcon >/dev/null 2>&1 || { echo "colcon not found: run it in a ROS container"; exit 1; }
: "${ROS_DISTRO:?ROS_DISTRO is not set: run it in a ROS container}"
if [ -z "${AMENT_PREFIX_PATH:-}" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
  set +u
  # shellcheck source=/dev/null
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
fi
args=("$@")
build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: scripts/bridge-test.sh [--build-only]"; exit 2; }
workspace=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/bridge
sanitize=0
tsan=0
case "${R2S_BRIDGE_SANITIZE:-}" in
  "" | 0) ;;
  1) sanitize=1; workspace=$workspace/sanitize ;;
  *) echo "R2S_BRIDGE_SANITIZE must be 1, 0 or unset (got '${R2S_BRIDGE_SANITIZE}')"; exit 2 ;;
esac
case "${R2S_SANITIZE:-}" in
  "") ;;
  thread) tsan=1; workspace=$workspace/tsan ;;
  *) echo "R2S_SANITIZE must be thread or unset (got '${R2S_SANITIZE}')"; exit 2 ;;
esac
if [ "$sanitize" = 1 ] && [ "$tsan" = 1 ]; then
  echo "R2S_BRIDGE_SANITIZE=1 and R2S_SANITIZE=thread cannot combine: their runtimes conflict"
  exit 2
fi
if [ "$sanitize" = 1 ]; then
  export LSAN_OPTIONS="suppressions=$root/bridge/lsan_suppressions.txt"
  export UBSAN_OPTIONS="print_stacktrace=1"
fi
if [ "$tsan" = 1 ]; then
  export TSAN_OPTIONS="suppressions=$root/bridge/tsan_suppressions.txt halt_on_error=1 print_stacktrace=1"
fi
# One isolation slot per run: a leased DDS domain, so concurrent suites never
# see each other's nodes. Held for the whole run, exactly like the build
# lock below. The pool base is 0, the domain a lone bridge run always used.
if [ -z "${R2S_E2E_LEASED:-}" ]; then
  exec env R2S_E2E_LEASED=1 R2S_E2E_DOMAIN_BASE=${R2S_E2E_DOMAIN_BASE:-0} \
    bash "$root/scripts/e2e-lease.sh" bash "$root/scripts/bridge-test.sh" "${args[@]}"
fi
# One lock for the bridge workspace, held for the entire run: a direct run
# and a suite run of one tree must not write the same binaries.
if [ -z "${R2S_BRIDGE_LOCKED:-}" ]; then
  mkdir -p "$workspace" || exit 1
  exec env R2S_BRIDGE_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$workspace/.lock" \
    bash "$root/scripts/bridge-test.sh" "${args[@]}"
fi
mkdir -p "$workspace" || exit 1
# One DDS domain per suite run, so parallel runs on the shared host never see
# each other's nodes: every process below inherits the same domain.
export ROS_DOMAIN_ID=${R2S_E2E_DOMAIN_ID:?e2e-lease.sh provides it}
echo "== bridge isolation: ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "== bridge: $ROS_DISTRO"
# R2S_WERROR=ON keeps our own builds strict; the farm proves the default.
cmake_args=(--cmake-args -DR2S_WERROR=ON)
# One seed for every shuffled suite: the bridge gtests share process-global
# state, so each run shuffles them (GTEST_SHUFFLE=1) with a printed seed.
# R2S_TEST_SEED replays the order locally.
seed=${R2S_TEST_SEED:-}
if [ -n "$seed" ]; then
  case $seed in *[!0-9]*)
    echo "R2S_TEST_SEED must be a positive integer (got '$seed')" >&2
    exit 2
    ;;
  esac
  # GTEST_RANDOM_SEED=0 shuffles from the clock, so seed 0 could not replay.
  case $seed in *[!0]*)
    ;;
  *)
    echo "R2S_TEST_SEED must be a positive integer (got '$seed')" >&2
    exit 2
    ;;
  esac
else
  seed=$(python3 -c 'import random; print(random.SystemRandom().randint(1, 999999))') || exit 1
fi
export GTEST_SHUFFLE=1
export GTEST_RANDOM_SEED=$seed
echo "== bridge: gtest shuffle seed $seed (replay with R2S_TEST_SEED=$seed)"
if [ "$sanitize" = 1 ]; then
  echo "== bridge: ASan and UBSan on"
  cmake_args+=( -DR2S_SANITIZE=ON)
elif [ "$tsan" = 1 ]; then
  echo "== bridge: TSan on"
  cmake_args+=( -DR2S_SANITIZE=thread)
fi

# The bridge links the installed r2s_core framing library, so its workspace
# builds the core first; colcon orders the rest by dependency.
colcon --log-base "$workspace/log" build \
  --base-paths core bridge \
  --build-base "$workspace/build" \
  --install-base "$workspace/install" \
  --event-handlers console_direct+ "${cmake_args[@]}" || exit 1
[ "$build_only" = 1 ] && exit 0

# shellcheck source=/dev/null
set +u
source "$workspace/install/setup.bash"
set -u
status=0
# The TSan leg covers the threaded tests: the helper threads live beside the
# waitable, the waker, the core port, the session and the router.
tsan_tests='^test_(link_waitable|server_waker|core_port|session|router)$'
if [ "$tsan" = 1 ]; then
  echo "== bridge: TSan leg runs $tsan_tests"
  colcon --log-base "$workspace/log" test \
    --base-paths core bridge \
    --build-base "$workspace/build" \
    --install-base "$workspace/install" \
    --packages-select r2s_bridge \
    --event-handlers console_direct+ \
    --return-code-on-test-failure \
    --ctest-args -R "$tsan_tests" --schedule-random || status=1
else
  colcon --log-base "$workspace/log" test \
    --base-paths core bridge \
    --build-base "$workspace/build" \
    --install-base "$workspace/install" \
    --event-handlers console_direct+ \
    --return-code-on-test-failure \
    --ctest-args --schedule-random || status=1
fi
colcon --log-base "$workspace/log" test-result --test-result-base "$workspace/build" --all --verbose || status=1
# The generator's hashes equal the installed type support's for every bundled
# type on this distro (docs/01-testing.md, section 9): pytest in this container.
python3 -m pytest gen/tests/test_installed_hashes.py || status=1
exit $status

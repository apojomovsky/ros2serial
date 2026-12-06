#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Profile one idle minute of the bridge over a pty pair, in the ROS
# environment the caller runs in: the dev image locally, CI's distro
# container otherwise. Builds stay under the shared build directory, so the
# tree stays clean. Usage: benchmark/bridge/profile.sh [--window SECONDS]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
command -v colcon >/dev/null 2>&1 || { echo "colcon not found: run it in a ROS container"; exit 1; }
: "${ROS_DISTRO:?ROS_DISTRO is not set: run it in a ROS container}"
base=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}
build=$base/benchmark/bridge
# One lock for the benchmark's workspace, held for the whole run: a direct run
# and a suite run of one tree must not write the same binaries.
if [ -z "${R2S_BENCH_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_BENCH_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/benchmark/bridge/profile.sh" "$@"
fi
mkdir -p "$build" || exit 1
# One isolation slot per run: a leased DDS domain, so the probe sees this
# bridge and no other suite's nodes on a shared host.
if [ -z "${R2S_E2E_LEASED:-}" ]; then
  exec env R2S_E2E_LEASED=1 R2S_E2E_DOMAIN_BASE=${R2S_E2E_DOMAIN_BASE:-0} \
    bash "$root/scripts/e2e-lease.sh" bash "$root/benchmark/bridge/profile.sh" "$@"
fi
export ROS_DOMAIN_ID=${R2S_E2E_DOMAIN_ID:?e2e-lease.sh provides it}

set +u
source "/opt/ros/$ROS_DISTRO/setup.bash"
set -u

# The bridge and the firmware both come from this tree, and the profile reads
# the node process alone: a stale install would profile other code.
bash "$root/scripts/bridge-test.sh" --build-only || exit 1
bash "$root/ports/posix/run.sh" --build-only || exit 1
set +u
source "$base/bridge/install/setup.bash"
set -u

# The image ships no profiler, so the script extracts a user-space strace
# from the distro package into the build directory: nothing is installed,
# since apt cannot write its system lists as this user.
strace_dir=$build/strace
if [ ! -f "$strace_dir/.ready" ]; then
  rm -rf "$strace_dir"
  mkdir -p "$strace_dir" "$build/debs" "$build/debs/partial"
  apt_lists=$build/apt-lists
  mkdir -p "$apt_lists/partial"
  apt_opts="-o Dir::State::Lists=$apt_lists -o Dir::Cache::Archives=$build/debs"
  # shellcheck disable=SC2086
  apt-get $apt_opts update || exit 1
  # strace's only non-libc dependency on noble is libunwind8: both debs
  # land side by side so the binary runs from the build directory.
  (cd "$build/debs" && apt-get $apt_opts download strace libunwind8) || exit 1
  for deb in "$build"/debs/strace_*.deb "$build"/debs/libunwind8_*.deb; do
    dpkg-deb -x "$deb" "$strace_dir" || exit 1
  done
  [ -x "$strace_dir/usr/bin/strace" ] || exit 1
  touch "$strace_dir/.ready"
fi
export R2S_BENCH_STRACE_LIBDIR="$strace_dir/usr/lib/x86_64-linux-gnu"

exec python3 "$root/benchmark/bridge/profile.py" \
  --bridge "$base/bridge/install/r2s_bridge/lib/r2s_bridge/bridge" \
  --firmware "$base/ports/posix/r2s_posix_firmware" \
  --strace "$strace_dir/usr/bin/strace" "$@"

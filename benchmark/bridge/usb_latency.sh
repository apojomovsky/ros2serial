#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Measure host-to-MCU latency over a real USB-serial port, in the ROS
# environment the caller runs in: the dev image locally, CI's distro
# container otherwise. The board behind PORT must run the echo sketch from
# benchmark/bridge/usb_echo. This is the maintainer hardware run of ticket
# 719: run it once per low_latency setting on each adapter under test and
# record the rows. Usage: benchmark/bridge/usb_latency.sh PORT=... [LOW_LATENCY=true|false]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
command -v colcon >/dev/null 2>&1 || { echo "colcon not found: run it in a ROS container"; exit 1; }
: "${ROS_DISTRO:?ROS_DISTRO is not set: run it in a ROS container}"
PORT=${PORT:-}
[ -n "$PORT" ] || { echo "usage: PORT=/dev/ttyUSB0 benchmark/bridge/usb_latency.sh [LOW_LATENCY=...]"; exit 2; }
LOW_LATENCY=${LOW_LATENCY:-true}
base=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}
build=$base/benchmark/bridge
# One lock for the benchmark's workspace, held for the whole run: a direct run
# and a suite run of one tree must not write the same binaries.
if [ -z "${R2S_BENCH_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_BENCH_LOCKED=1 PORT="$PORT" LOW_LATENCY="$LOW_LATENCY" \
    bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/benchmark/bridge/usb_latency.sh" "$@"
fi
mkdir -p "$build" || exit 1
# One isolation slot per run: a leased DDS domain, so the probe sees this
# bridge and no other suite's nodes on a shared host.
if [ -z "${R2S_E2E_LEASED:-}" ]; then
  exec env R2S_E2E_LEASED=1 R2S_E2E_DOMAIN_BASE=${R2S_E2E_DOMAIN_BASE:-0} PORT="$PORT" \
    LOW_LATENCY="$LOW_LATENCY" bash "$root/scripts/e2e-lease.sh" \
    bash "$root/benchmark/bridge/usb_latency.sh" "$@"
fi
export ROS_DOMAIN_ID=${R2S_E2E_DOMAIN_ID:?e2e-lease.sh provides it}

set +u
source "/opt/ros/$ROS_DISTRO/setup.bash"
set -u

# The bridge comes from this tree: a stale install would measure other code.
bash "$root/scripts/bridge-test.sh" --build-only || exit 1
set +u
source "$base/bridge/install/setup.bash"
set -u

flag="--low-latency"
[ "$LOW_LATENCY" = true ] || flag="--no-low-latency"
exec python3 "$root/benchmark/bridge/usb_latency.py" \
  --bridge "$base/bridge/install/r2s_bridge/lib/r2s_bridge/bridge" \
  --port "$PORT" "$flag" "$@"

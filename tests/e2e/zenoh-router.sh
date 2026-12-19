#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# One Zenoh router start for the e2e runners. run.sh, run-avr.sh and
# run-soak.sh source this file and call r2s_start_zenoh_router instead of
# launching rmw_zenohd behind a fixed sleep: the helper writes the router
# and session configs, keeps the router output in scenario-logs/zenohd.log
# and polls the port until it accepts TCP or the deadline passes.

# Start the Zenoh router and wait until it listens.
# Usage: r2s_start_zenoh_router <binary> <port> <build-dir> [wait-secs]
# Exports ZENOH_ROUTER_CONFIG_URI and ZENOH_SESSION_CONFIG_URI and sets
# R2S_ZENOH_ROUTER_PID to the router pid. Multicast scouting stays off, as
# in the distro default: otherwise every leased router joins one multicast
# group and concurrent suites merge no matter the port. Prints the router
# log and returns nonzero when the router dies or never listens. The wait
# defaults to R2S_ZENOH_ROUTER_WAIT_S, 30 seconds when unset.
r2s_start_zenoh_router() {
  local binary=$1
  local port=$2
  local build=$3
  local deadline=${4:-${R2S_ZENOH_ROUTER_WAIT_S:-30}}
  local router_config=$build/zenoh-router-$port.json5
  local session_config=$build/zenoh-session-$port.json5
  local log=$build/scenario-logs/zenohd.log
  local pid
  local start
  mkdir -p "$build/scenario-logs" || return 1
  printf '{\n  mode: "router",\n  scouting: { multicast: { enabled: false } },\n  listen: {\n    endpoints: ["tcp/127.0.0.1:%s"],\n  },\n}\n' "$port" >"$router_config" || return 1
  printf '{\n  scouting: { multicast: { enabled: false } },\n  connect: {\n    endpoints: ["tcp/127.0.0.1:%s"],\n  },\n}\n' "$port" >"$session_config" || return 1
  export ZENOH_ROUTER_CONFIG_URI=$router_config
  export ZENOH_SESSION_CONFIG_URI=$session_config
  echo "== zenoh router start port=$port binary=$binary" >>"$log" || return 1
  "$binary" >>"$log" 2>&1 &
  pid=$!
  # shellcheck disable=SC2034 # the runners read the pid to stop the router.
  R2S_ZENOH_ROUTER_PID=$pid
  start=$SECONDS
  while [ $((SECONDS - start)) -lt "$deadline" ]; do
    kill -0 "$pid" 2>/dev/null || break
    if (echo >/dev/tcp/127.0.0.1/"$port") 2>/dev/null; then
      return 0
    fi
    sleep 0.2
  done
  if kill -0 "$pid" 2>/dev/null; then
    echo "rmw_zenohd on port $port never listened within ${deadline}s"
  else
    echo "rmw_zenohd on port $port died"
  fi
  cat "$log"
  kill "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  return 1
}

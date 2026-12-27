#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The one place that refreshes the rosdep cache, so a busy rule host costs
# seconds instead of a whole rerun. rosdep downloads its rules from GitHub's
# raw content host, which now and then answers 503 or drops the connection.
# Bound: 3 attempts, pausing 5 and then 15 seconds between them. Any other
# error fails at once, and the exit code is always rosdep's own.
# Usage: rosdep-update.sh
# R2S_ROSDEP names the rosdep to run, as it does for tools/rosdep_audit.py.
set -uo pipefail
[ $# -eq 0 ] || { echo "usage: rosdep-update.sh" >&2; exit 2; }

pauses=(5 15)
tries=$((${#pauses[@]} + 1))
errors=$(mktemp) || exit 1
trap 'rm -f "$errors"' EXIT

# How urllib words a 503 and a connection that failed or dropped. A failed
# certificate check or an unknown host name stays out: waiting fixes neither.
retryable='HTTP Error 503|Connection (reset|refused|timed out)|Network is unreachable|Temporary failure in name resolution|timed out|Remote end closed connection'

for ((attempt = 1; ; attempt++)); do
  # Only stderr goes through tee, and both streams reach the log.
  { "${R2S_ROSDEP:-rosdep}" update 2>&1 >&3 | tee "$errors" >&2; } 3>&1
  rc=${PIPESTATUS[0]}
  [ "$rc" -ne 0 ] || exit 0
  failed="rosdep-update.sh: attempt $attempt/$tries failed (rc=$rc)"
  if ! grep -Eq "$retryable" "$errors"; then
    echo "$failed, not retryable, giving up" >&2
    exit "$rc"
  fi
  if [ "$attempt" -ge "$tries" ]; then
    echo "$failed, the rule host is still unreachable; rerun the job" >&2
    exit "$rc"
  fi
  pause=${pauses[attempt - 1]}
  echo "$failed, retrying in ${pause}s" >&2
  sleep "$pause"
done

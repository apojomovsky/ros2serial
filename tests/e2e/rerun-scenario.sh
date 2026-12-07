#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# One failed scenario gets one more chance, and a recovered flake is counted.
# Both runners source this file and route every scenario launch through
# r2s_rerun_scenario, so no workflow loops over a whole suite: a load
# transient fails one attempt and the rerun recovers it, while a real
# regression fails both attempts and stays red. A recovery warns on the
# job's annotation channel and appends the tag to the flakes record the
# job uploads, so the first-attempt failure is never silent.

# Usage: r2s_rerun_scenario <flake-tag> <log> <flakes-file> <command...>
# Returns the command's exit code, or the rerun's when the first attempt
# fails. Warns and records the tag when the rerun recovers the scenario.
r2s_rerun_scenario() {
  local tag=$1
  local log=$2
  local flakes=$3
  shift 3
  local code=0
  "$@" 2>&1 | tee "$log"
  code=${PIPESTATUS[0]}
  [ "$code" -eq 0 ] && return 0
  echo "== e2e rerun after first-attempt failure ($tag exit=$code)" | tee -a "$log"
  "$@" 2>&1 | tee -a "$log"
  code=${PIPESTATUS[0]}
  [ "$code" -eq 0 ] || return "$code"
  echo "::warning::e2e-flake: $tag"
  echo "e2e-flake: $tag" >>"$flakes"
  return 0
}

#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# One CI leg's share of the avr suite. R2S_E2E_AVR_SHARD=i/n runs the items
# whose index in the list below is i modulo n, each across every RMW and
# board its loop walks; unset or empty runs them all. run-avr.sh sources
# this file and asks r2s_avr_in_shard before each item, so the e2e-avr
# matrix splits the suite while every leg still builds the whole firmware.
# The list follows run-avr.sh's own order, so the heavy full-product
# scenarios alternate between the legs.

r2s_avr_items="test_scenario_1_avr test_scenario_2_avr test_scenario_3_avr
test_scenario_4_avr test_scenario_12_avr test_scenario_14_avr
test_scenario_16_avr test_scenario_17_avr test_scenario_18_avr
test_scenario_19_avr test_baud_matrix_avr test_scenario_6_avr
test_scenario_7_avr test_scenario_9_avr test_scenario_10_avr
test_hardware_check_avr"

# Usage: r2s_avr_shard_check
# Returns 1 with a message when R2S_E2E_AVR_SHARD is set but not i/n with
# 0 <= i < n, so a typo in a matrix leg fails before any build.
r2s_avr_shard_check() {
  local spec=${R2S_E2E_AVR_SHARD:-}
  [ -z "$spec" ] && return 0
  if [[ "$spec" =~ ^(0|[1-9][0-9]*)/([1-9][0-9]*)$ ]] &&
    [ "${BASH_REMATCH[1]}" -lt "${BASH_REMATCH[2]}" ]; then
    return 0
  fi
  echo "run-avr: R2S_E2E_AVR_SHARD=$spec is not i/n with 0 <= i < n" >&2
  return 1
}

# Usage: r2s_avr_in_shard <item>
# Returns 0 when this run's shard owns the item. A name missing from the
# list runs in every shard, so a new item can never drop out of the suite.
r2s_avr_in_shard() {
  local spec=${R2S_E2E_AVR_SHARD:-}
  [ -z "$spec" ] && return 0
  local index=${spec%/*}
  local count=${spec#*/}
  local position=0
  local item
  for item in $r2s_avr_items; do
    if [ "$item" = "$1" ]; then
      [ $((position % count)) -eq "$index" ]
      return
    fi
    position=$((position + 1))
  done
  echo "run-avr: $1 is not in the shard list, so every shard runs it" >&2
  return 0
}

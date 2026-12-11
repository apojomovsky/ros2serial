#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Known-gap skips for the example builds, named by sketch with their ticket.
# build-examples.sh sources this file and asks skip_example before each
# firmware unit; a listed sketch skips every board and leg with its ticket
# printed, so the matrix stays blocking while the gap is open. Entries live
# in ci/examples-known-gaps.txt as `<sketch> #<ticket>: <reason>`, and
# R2S_EXAMPLES_KNOWN_GAPS points at a fixture instead in tests.
_skip_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

# Every firmware unit build-examples.sh can skip: the bare-AVR layouts plus
# each sketch the Uno and Mega legs compile. A name outside this set passes
# the format but skips nothing, so membership fails the run instead.
SKIPPABLE=(
  cmake_minimal custom_interfaces
  arduino_minimal arduino_action arduino_service arduino_range
  arduino_hello arduino_blink arduino_button arduino_button_led
  arduino_servo arduino_tutorial arduino_xmacro arduino_static arduino_xmacro_c
  arduino_xmacro_custom
)

# The gaps registry this run reads: the fixture override wins in tests.
_examples_gaps_file() {
  if [ -n "${R2S_EXAMPLES_KNOWN_GAPS:-}" ]; then
    printf '%s' "$R2S_EXAMPLES_KNOWN_GAPS"
  else
    printf '%s' "$_skip_root/ci/examples-known-gaps.txt"
  fi
}

# Split one registry line into name, ticket and reason, one per line. A line
# outside `<sketch> #<ticket>: <reason>` fails, as does a name outside
# SKIPPABLE or an empty reason, so a typo never silences a build.
_examples_split_line() {
  local line=$1 name rest ticket reason
  case "$line" in
  *' #'*': '*) ;;
  *)
    echo "build-examples-skip: bad gaps line (want '<sketch> #<ticket>: <reason>'): $line" >&2
    return 1
    ;;
  esac
  name=${line%% *}
  rest=${line#* #}
  ticket=${rest%%:*}
  reason=${rest#*:}
  reason=${reason# }
  case "$name" in
  '' | *[!a-z0-9_-]*)
    echo "build-examples-skip: bad gaps line (want '<sketch> #<ticket>: <reason>'): $line" >&2
    return 1
    ;;
  esac
  case "$ticket" in
  '' | *[!0-9]*)
    echo "build-examples-skip: bad gaps line (want '<sketch> #<ticket>: <reason>'): $line" >&2
    return 1
    ;;
  esac
  if [ -z "$reason" ]; then
    echo "build-examples-skip: bad gaps line (want '<sketch> #<ticket>: <reason>'): $line" >&2
    return 1
  fi
  case " ${SKIPPABLE[*]} " in
  *" $name "*) ;;
  *)
    echo "build-examples-skip: $name skips nothing: not a unit build-examples.sh guards" >&2
    return 1
    ;;
  esac
  printf '%s\n%s\n%s\n' "$name" "$ticket" "$reason"
}

# Fail when the registry itself is wiring, not a gap: missing, unreadable,
# carrying a bad line, or naming one sketch twice, where first-wins would
# hide a stale entry. Runs once before any firmware builds.
check_examples_gaps() {
  local gaps line seen parts name
  gaps=$(_examples_gaps_file)
  if [ ! -f "$gaps" ]; then
    echo "build-examples-skip: gaps file not found: $gaps" >&2
    return 1
  fi
  seen=''
  while IFS= read -r line || [ -n "$line" ]; do
    case "$line" in
    '' | '#'*) continue ;;
    esac
    parts=$(_examples_split_line "$line") || return 1
    name=${parts%%$'\n'*}
    case " $seen " in
    *" $name "*)
      echo "build-examples-skip: duplicate gaps entry for $name" >&2
      return 1
      ;;
    esac
    seen="$seen $name"
  done <"$gaps"
}

# Ask whether a sketch sits out this run: prints its ticket and returns 0
# when listed, returns 1 when it builds. The registry stays small, so each
# ask scans it again instead of caching state across the build.
skip_example() {
  local want=$1 gaps line parts name ticket reason
  gaps=$(_examples_gaps_file)
  while IFS= read -r line || [ -n "$line" ]; do
    case "$line" in
    '' | '#'*) continue ;;
    esac
    parts=$(_examples_split_line "$line") || return 1
    name=${parts%%$'\n'*}
    if [ "$name" = "$want" ]; then
      ticket=$(printf '%s' "$parts" | sed -n '2p')
      reason=$(printf '%s' "$parts" | sed -n '3p')
      echo "skip $want until #$ticket: $reason"
      return 0
    fi
  done <"$gaps"
  return 1
}

#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Wait until one `ros2 topic list` holds every named topic, or none of them
# with --gone, asking up to 60 times one second apart. Discovery reports the
# topics one by one, so a list that holds one says nothing about the rest.
# Prints the list that passed. On failure it names the topics at fault and
# prints the last list and the bridge log.
# Usage: wait-topics.sh --label NAME --log BRIDGE_LOG [--gone] -- TOPIC...
set -uo pipefail

usage() { echo "usage: wait-topics.sh --label NAME --log BRIDGE_LOG [--gone] -- TOPIC..." >&2; exit 2; }

label=""
log=""
gone=""
while [ $# -gt 0 ]; do
    case "$1" in
    --label) [ $# -ge 2 ] || usage; label=$2; shift 2 ;;
    --log) [ $# -ge 2 ] || usage; log=$2; shift 2 ;;
    --gone) gone=1; shift ;;
    --) shift; break ;;
    *) usage ;;
    esac
done
[ -n "$label" ] && [ -n "$log" ] && [ $# -ge 1 ] || usage

tries=60
seen=""
wrong=""
for _ in $(seq 1 "$tries"); do
    # A failed call proves nothing either way: its empty answer must not
    # count as a graph the topics have left.
    if seen=$(ros2 topic list 2>&1); then
        wrong=""
        for topic in "$@"; do
            if grep -qxF -- "$topic" <<<"$seen"; then
                [ -z "$gone" ] || wrong="$wrong $topic"
            else
                [ -n "$gone" ] || wrong="$wrong $topic"
            fi
        done
        [ -n "$wrong" ] || { echo "$seen"; exit 0; }
    else
        wrong=" $*"
    fi
    sleep 1
done

{
    if [ -n "$gone" ]; then
        echo "$label: after $tries lists, leftover topics:$wrong"
    else
        echo "$label: after $tries lists, missing topics:$wrong"
    fi
    echo "$label: the last ros2 topic list:"
    echo "$seen"
    echo "$label: the bridge log, $log:"
    cat "$log"
} >&2
exit 1

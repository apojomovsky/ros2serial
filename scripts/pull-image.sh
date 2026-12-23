#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Pull one image from the first reference that answers, and print that
# reference alone on stdout. The references name the same image on different
# registries, best first; each carries a digest, so any of them is the same
# bytes. The whole list is retried with a doubling delay.
# Usage: pull-image.sh REF@sha256:... [REF@sha256:...]
# Exit codes: 0 present, 1 every attempt failed, 2 usage.
set -uo pipefail

[ $# -ge 1 ] || { echo "usage: pull-image.sh REF@sha256:... [REF@sha256:...]" >&2; exit 2; }
for ref in "$@"; do
  [[ $ref =~ ^[^@[:space:]]+@sha256:[0-9a-f]{64}$ ]] || {
    echo "pull-image.sh: not a digest-pinned reference: '$ref'" >&2
    exit 2
  }
done
for ref in "$@"; do
  if docker image inspect "$ref" >/dev/null 2>&1; then
    echo "$ref"
    exit 0
  fi
done

tries=${R2S_PULL_TRIES:-4}
delay=${R2S_PULL_DELAY:-5}
for ((attempt = 1; attempt <= tries; attempt++)); do
  for ref in "$@"; do
    if timeout 300 docker pull "$ref" >&2; then
      echo "$ref"
      exit 0
    fi
  done
  if [ "$attempt" -lt "$tries" ]; then
    echo "pull-image.sh: attempt $attempt/$tries failed, retrying in ${delay}s" >&2
    sleep "$delay"
    delay=$((delay * 2))
  fi
done
echo "pull-image.sh: $tries attempts failed" >&2
exit 1

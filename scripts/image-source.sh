#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Print the reference to pull a Docker Hub image from: the image as given
# while Docker Hub serves it, else the first public mirror that does.
# Hosted runners ship with a Docker Hub login no workflow here controls, and
# while Docker Hub rejects it every pull fails, public images included
# (#1099). The mirrors take no login, but they throttle shared runner
# addresses, so they stand in for Docker Hub instead of replacing it.
#
# The probe reads one manifest and pulls no layer. When nothing answers, the
# image is printed as given, so the pull itself reports the error.
# Usage: image-source.sh IMAGE, a Docker Hub name such as ros:TAG@sha256:...
set -uo pipefail

[ $# -eq 1 ] && [ -n "$1" ] || { echo "usage: image-source.sh IMAGE" >&2; exit 2; }
image=$1
if docker image inspect "$image" >/dev/null 2>&1; then
  echo "$image"
  exit 0
fi

case $image in
*/*) sources=("$image" "mirror.gcr.io/$image") ;;
*) sources=("$image" "mirror.gcr.io/library/$image" "public.ecr.aws/docker/library/$image") ;;
esac

serves() {
  local ref=$1 name=${1%%@*}
  # Given both, docker manifest looks up the tag and refuses a moved one.
  if [[ $ref == *@* ]]; then
    [[ ${name##*/} == *:* ]] && name=${name%:*}
    ref=$name@${ref#*@}
  fi
  timeout 10 docker manifest inspect "$ref" 2>&1 >/dev/null | head -n 1 >&2
  return "${PIPESTATUS[0]}"
}

# Bounded so three hanging images still fit the pins jobs' five minutes.
tries=${R2S_PROBE_TRIES:-2}
delay=${R2S_PROBE_DELAY:-10}
for ((attempt = 1; attempt <= tries; attempt++)); do
  for ref in "${sources[@]}"; do
    if serves "$ref"; then
      [ "$ref" = "$image" ] || echo "image-source.sh: Docker Hub refused $image, using $ref" >&2
      echo "$ref"
      exit 0
    fi
  done
  [ "$attempt" -eq "$tries" ] || sleep "$((delay * attempt))"
done
echo "image-source.sh: no registry serves $image" >&2
echo "$image"

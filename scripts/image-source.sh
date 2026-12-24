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
# Every reference printed carries the digest given, so a mirror can only serve
# the same bytes; an image without one is refused.
# Usage: image-source.sh IMAGE@sha256:DIGEST, a Docker Hub name.
set -uo pipefail

[ $# -eq 1 ] && [[ $1 =~ ^[^@[:space:]]+@sha256:[0-9a-f]{64}$ ]] || {
  echo "usage: image-source.sh IMAGE@sha256:DIGEST" >&2
  exit 2
}
image=$1
if docker image inspect "$image" >/dev/null 2>&1; then
  echo "$image"
  exit 0
fi

case $image in
*/*) sources=("$image" "mirror.gcr.io/$image") ;;
*) sources=("$image" "mirror.gcr.io/library/$image" "public.ecr.aws/docker/library/$image") ;;
esac

# One request. docker manifest inspect would fetch every platform's manifest.
# The prefix tells scripts/ci_infra_retry.py a refused probe from a failed pull.
serves() {
  timeout 10 docker buildx imagetools inspect --raw "$1" 2>&1 >/dev/null |
    sed 's/^/image-source.sh: /' >&2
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

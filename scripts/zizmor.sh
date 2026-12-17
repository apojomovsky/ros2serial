#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Audit the workflows and composite actions with the pinned zizmor.
# Fails on medium findings and above, so a template-injection probe fails
# the gate. Runs offline, so CI needs no token and no network.
# Usage: zizmor.sh [PATH...]: defaults to .github.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2

versions=${R2S_VERSIONS_ENV:-$root/ci/versions.env}
pin=$(sed -n 's/^ZIZMOR_VERSION=//p' "$versions" 2>/dev/null | tail -1)
[ -n "$pin" ] || {
  echo "zizmor: $versions names no ZIZMOR_VERSION" >&2
  exit 2
}
command -v zizmor >/dev/null 2>&1 || {
  echo "zizmor not found: run it in the dev image" >&2
  exit 1
}
got=$(zizmor --version 2>/dev/null | grep -o '[0-9][0-9.]*' | head -1)
[ "$got" = "$pin" ] || {
  echo "zizmor $got is not the pinned $pin: refresh ci/versions.env" >&2
  exit 1
}

paths=("$@")
[ "$#" -gt 0 ] || paths=(.github)
zizmor --no-progress --offline --min-severity medium "${paths[@]}"

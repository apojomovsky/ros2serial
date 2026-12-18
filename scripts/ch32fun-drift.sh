#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Diff the vendored ch32fun copy against its pinned upstream commit.
# ports/ch32v/ch32fun/ holds the upstream ch32fun/ directory plus its
# LICENSE, and ci/versions.env pins the commit as CH32FUN_COMMIT. Any
# difference fails, so an edit to vendored sources is always a deliberate
# pin bump, never silent bit rot. The tarball downloads once into the
# cache; R2S_CH32FUN_TARBALL points at a fetched tarball instead (tests).
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2

versions=${R2S_VERSIONS_ENV:-$root/ci/versions.env}
vendored=${R2S_CH32FUN_DIR:-$root/ports/ch32v/ch32fun}
base=${R2S_CH32FUN_URL_BASE:-https://github.com/cnlohr/ch32fun/archive}
cache=${R2S_CACHE_DIR:-$HOME/.cache/ros2serial}/ch32fun

commit=$(sed -n 's/^CH32FUN_COMMIT=//p' "$versions" 2>/dev/null | tail -1)
case "$commit" in
  ????????????????????????????????????????)
    case "$commit" in
      *[!0-9a-f]*) commit="" ;;
    esac
    ;;
  *) commit="" ;;
esac
[ -n "$commit" ] || {
  echo "ch32fun-drift: $versions names no CH32FUN_COMMIT full commit hash" >&2
  exit 1
}
[ -d "$vendored" ] || {
  echo "ch32fun-drift: no vendored copy at $vendored" >&2
  exit 1
}

tarball=${R2S_CH32FUN_TARBALL:-$cache/ch32fun-$commit.tar.gz}
if [ ! -f "$tarball" ]; then
  command -v curl >/dev/null 2>&1 || {
    echo "ch32fun-drift: cannot fetch the pinned tree: no curl on PATH" >&2
    exit 1
  }
  mkdir -p "$cache" || exit 1
  url="$base/$commit.tar.gz"
  # A failed fetch must leave no partial tarball behind: the next run
  # would reuse it and misreport a corrupt cache instead of retrying.
  curl -fsSL --remove-on-error -o "$tarball" "$url" || {
    echo "ch32fun-drift: cannot fetch $url" >&2
    exit 1
  }
fi

work=$(mktemp -d) || exit 1
trap 'rm -rf "$work"' EXIT
top="ch32fun-$commit"
tar -xzf "$tarball" -C "$work" "$top/ch32fun" "$top/LICENSE" 2>/dev/null || {
  echo "ch32fun-drift: $tarball holds no $top/ch32fun tree" >&2
  exit 1
}
mkdir "$work/expect" || exit 1
cp -R "$work/$top/ch32fun/." "$work/expect/" || exit 1
cp "$work/$top/LICENSE" "$work/expect/LICENSE" || exit 1

if out=$(diff -r "$work/expect" "$vendored"); then
  echo "ch32fun-drift: the vendored copy matches upstream $commit"
else
  printf '%s\n' "$out"
  echo "ch32fun-drift: the vendored copy drifts from upstream $commit" >&2
  exit 1
fi

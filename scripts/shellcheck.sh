#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Run the pinned shellcheck over the shell sources. Part of the LINT
# section of the suite. Defaults to the tracked shells under scripts/,
# tests/, ports/ and .githooks/; extra paths append through arguments or
# R2S_SHELLCHECK_EXTRA. Inline disables carry the reason, so a finding
# stays only with its justification.
# Usage: shellcheck.sh [FILE...]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2

versions=${R2S_VERSIONS_ENV:-$root/ci/versions.env}
pin=$(sed -n 's/^SHELLCHECK_VERSION=//p' "$versions" 2>/dev/null | tail -1)
[ -n "$pin" ] || {
  echo "shellcheck: $versions names no SHELLCHECK_VERSION" >&2
  exit 2
}
command -v shellcheck >/dev/null 2>&1 || {
  echo "shellcheck not found: run it in the dev image" >&2
  exit 1
}
got=$(shellcheck --version 2>/dev/null | grep -o 'version: [0-9][0-9.]*' | grep -o '[0-9][0-9.]*' | head -1)
[ "$got" = "$pin" ] || {
  echo "shellcheck $got is not the pinned $pin: refresh ci/versions.env" >&2
  exit 1
}

files=()
if [ "$#" -gt 0 ]; then
  files=("$@")
else
  while IFS= read -r name; do
    files+=("$name")
  done < <(git ls-files -- 'scripts/*.sh' 'tests/**/*.sh' 'ports/**/*.sh' '.githooks/*')
fi
extra=()
if [ -n "${R2S_SHELLCHECK_EXTRA:-}" ]; then
  read -ra extra <<<"$R2S_SHELLCHECK_EXTRA"
fi
[ "${#files[@]}" -gt 0 ] || [ "${#extra[@]}" -gt 0 ] || exit 0
shellcheck -S warning -x "${files[@]}" "${extra[@]}"

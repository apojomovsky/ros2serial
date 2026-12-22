#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Python type gate: mypy over the annotated generator. Part of the LINT
# section of the suite, beside the ruff gate in lint-python.sh: ruff
# checks style, mypy checks the annotations. Third-party imports stay
# unchecked: their stubs are not shipped, so the gate would fail on the
# import instead of the annotation. R2S_MYPY_EXTRA names extra files to
# check with the same run; the must-fail test points it at its fixture.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
ver=$(grep '^MYPY_VERSION=' "$root/ci/versions.env" | cut -d= -f2)
[ -n "$ver" ] || {
  echo "mypy: ci/versions.env names no MYPY_VERSION" >&2
  exit 1
}
got=$(python3 -m mypy --version 2>&1) || {
  echo "mypy not found: install the versions pinned in ci/versions.env"
  exit 1
}
case "$got" in
  "mypy $ver"*) ;;
  *)
    echo "mypy: version drift: want $ver, got $got" >&2
    exit 1
    ;;
esac
cache=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/mypy
mkdir -p "$cache" || exit 1
extra=()
if [ -n "${R2S_MYPY_EXTRA:-}" ]; then
  read -ra extra <<<"$R2S_MYPY_EXTRA"
fi
python3 -m mypy --ignore-missing-imports --cache-dir="$cache" gen/r2s_gen "${extra[@]}"

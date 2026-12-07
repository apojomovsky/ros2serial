#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The project's Python interpreter, printed on stdout. R2S_PYTHON_EXECUTABLE
# wins when set; otherwise the first python3 on PATH that imports the
# project's modules (yaml). CMake's FindPython3 picks the newest interpreter
# it finds, so a newer user install without those modules would otherwise
# shadow the build. Every core configure passes this path as
# -DPython3_EXECUTABLE instead of searching again.
# Usage: r2s-python.sh
set -uo pipefail
if [ -n "${R2S_PYTHON_EXECUTABLE:-}" ]; then
  if [ -x "$R2S_PYTHON_EXECUTABLE" ] && [ ! -d "$R2S_PYTHON_EXECUTABLE" ]; then
    echo "$R2S_PYTHON_EXECUTABLE"
    exit 0
  fi
  echo "r2s-python: R2S_PYTHON_EXECUTABLE is not executable: $R2S_PYTHON_EXECUTABLE" >&2
  exit 1
fi
seen=""
IFS=: read -r -a dirs <<<"${PATH:-}" || true
for dir in ${dirs[@]+"${dirs[@]}"}; do
  [ -n "$dir" ] || dir="."
  candidate="$dir/python3"
  case ":$seen:" in
    *":$candidate:"*) continue ;;
  esac
  seen="$seen:$candidate"
  if [ -x "$candidate" ] && [ ! -d "$candidate" ] \
    && "$candidate" -c "import yaml" >/dev/null 2>&1; then
    echo "$candidate"
    exit 0
  fi
done
echo "r2s-python: no python3 with yaml on PATH; set R2S_PYTHON_EXECUTABLE" >&2
exit 1

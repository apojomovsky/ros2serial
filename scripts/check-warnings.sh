#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The warnings gate: the core builds clean with -Werror under gcc and clang
# (the flags are in core/CMakeLists.txt), the fuzz targets compile under the
# same flags, and cppcheck reports nothing.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
status=0
bash "$root/scripts/core-test.sh" --build-only gcc clang || status=1

# Scripts/fuzz.sh builds the targets with sanitizers; this gate keeps them
# compiling under the core's own flags without a full libFuzzer build, read
# from the same core/features.env file, so a channel the harness configures
# stays declared here too.
defines=()
while IFS='=' read -r name value; do
  case "$name" in '' | '#'*) continue ;; esac
  if [ "$value" = 1 ]; then
    defines+=("-D$name")
  else
    defines+=("-D$name=$value")
  fi
done <"$root/core/features.env"
# The fuzz build refuses an empty flag set; this gate fails the same way
# instead of syntax-checking the targets with no feature macros.
[ "${#defines[@]}" -gt 0 ] || {
  echo "core/features.env holds no feature macros"
  status=1
}
if [ "${#defines[@]}" -gt 0 ]; then
  for source in "$root"/core/fuzz/*.c; do
    [ -e "$source" ] || continue
    clang -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow \
      -Wstrict-prototypes -Wmissing-prototypes -Wundef \
      "${defines[@]}" \
      -I "$root/core/include" -fsyntax-only "$source" || status=1
  done
fi

bash "$root/scripts/cppcheck.sh" || status=1
exit $status

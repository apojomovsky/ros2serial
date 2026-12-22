#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Compile the port in this directory against the real core with the host
# compiler, then prove the port object defines the contract's symbols.
# Copying this directory to ports/<name>/ and renaming its sources is
# enough: every path below derives from this script's location, so the
# copy checks itself under its own name. Builds go under R2S_BUILD_DIR,
# so the tree stays clean. Usage: build.sh [--out DIR]
set -uo pipefail
port_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
port=$(basename "$port_dir")
port_upper=$(echo "$port" | tr '[:lower:]' '[:upper:]')
root=$(cd "$port_dir/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/ports/$port
self="ports/$port/build.sh"
# One lock for the port build directory, held for the entire run: build
# and test runs of one tree must not write the same objects at once.
lock_var="R2S_${port_upper}_BUILD_LOCKED"
if [ -z "${!lock_var:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env "$lock_var=1" bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$port_dir/build.sh" "$@"
fi
mkdir -p "$build" || exit 1

out=""
while [ "$#" -gt 0 ]; do
  case "$1" in
    --out)
      [ "$#" -ge 2 ] || { echo "$self: '--out' needs a value" >&2; exit 2; }
      out=$2
      shift 2
      ;;
    -h|--help) echo "usage: $self [--out DIR]" >&2; exit 0 ;;
    *) echo "$self: unknown option '$1'" >&2; exit 2 ;;
  esac
done
[ -n "$out" ] || out="$build/obj"
mkdir -p "$out" || exit 1

command -v nm >/dev/null 2>&1 || { echo "$self: nm not found" >&2; exit 1; }
cc=${CC:-gcc}
# The core never defaults the frame limit (#640), and this template carries no
# generated configuration to read one from, so it pins the value every port
# copy starts with. A real port takes its own from r2s_generated.h, as
# ports/stm32/build.sh and ports/rp2040/build.sh do. The ring switch is the
# same one run.sh carries: the port feeds the core's receive ring.
limit="-DR2S_MAX_FRAME=128"
ring="-DR2S_WITH_RX_RING"
"$cc" -std=c99 -Werror -Wall -Wextra -Wconversion -Wshadow \
  -Wstrict-prototypes -Wmissing-prototypes -Wundef \
  "$limit" "$ring" -I"$root/core/include" -I"$port_dir" \
  -c "$port_dir/r2s_${port}_port.c" \
  -o "$out/r2s_${port}_port.o" || exit 1
status=0
for src in "$root"/core/src/*.c; do
  case "$src" in
    */test_reset.c) continue ;;
  esac
  name=$(basename "$src" .c)
  "$cc" -std=c99 -Werror -Wall -Wextra -Wconversion -Wshadow \
    -Wstrict-prototypes -Wmissing-prototypes -Wundef \
    "$limit" "$ring" -I"$root/core/include" \
    -c "$src" -o "$out/$name.o" || status=1
done
[ "$status" -eq 0 ] || { echo "$self: compilation failed" >&2; exit 1; }

# Compiling alone cannot tell a port that forgot a contract function,
# so the defined symbols are listed: the port carries the write, the
# tick and the interrupt feeding the ring, while r2s_port_read comes
# from the core's ring and must not be defined twice.
missing=""
for sym in r2s_port_write r2s_port_tx_free r2s_port_tick r2s_${port}_isr; do
  grep -q " T $sym$" < <(nm "$out/r2s_${port}_port.o") || missing="$missing $sym"
done
[ -z "$missing" ] || { echo "$self: no defined symbol for$missing" >&2; exit 1; }
grep -q " T r2s_port_read$" < <(nm "$out/rx.o") ||
  { echo "$self: no defined symbol for r2s_port_read in rx.o" >&2; exit 1; }
if grep -q " T r2s_port_read$" < <(nm "$out/r2s_${port}_port.o"); then
  echo "$self: r2s_port_read is defined twice (port and ring)" >&2
  exit 1
fi
echo "$port build: port and core compile, and the port defines the contract, at $out"

#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build the STM32F103 minimal firmware: resolve the pinned xPack Arm
# toolchain (the image, an override, or a verified fetch into the cache),
# generate the firmware pair from the shared ports/common config, stage
# the core with the Blue Pill glue, then link one firmware. Builds go
# under R2S_BUILD_DIR, so the tree stays clean.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/examples
out=$build/stm32
stage_only=0
# One lock for the examples build directory, held for the whole run: a direct
# run and a suite run of one tree must not write the same ELF at once.
if [ -z "${R2S_STM32_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_STM32_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/ports/stm32/build.sh" "$@"
fi
mkdir -p "$build" || exit 1

while [ "$#" -gt 0 ]; do
  case "$1" in
    --out)
      # A missing value must fail, not loop: shift 2 with one argument
      # leaves the option in place and the parse never advances.
      [ "$#" -ge 2 ] || { echo "ports/stm32/build.sh: '$1' needs a value" >&2; exit 2; }
      out=$2
      shift 2
      ;;
    --stage-only) stage_only=1; shift ;;
    -h|--help) echo "usage: ports/stm32/build.sh [--out DIR] [--stage-only]" >&2; exit 0 ;;
    *) echo "ports/stm32/build.sh: unknown option '$1'" >&2; exit 2 ;;
  esac
done

self="ports/stm32/build.sh"
# shellcheck source=ports/common/arm_toolchain.sh
. "$root/ports/common/arm_toolchain.sh"

# A fresh output tree: a renamed linker section must not leave the
# previous link beside the new one for the reporters to measure. The
# empty and root paths are refused before anything is removed.
case "$out" in
  ""|/) echo "ports/stm32/build.sh: refusing to clear '$out'" >&2; exit 2 ;;
esac
rm -rf "$out"
mkdir -p "$out" || exit 1
# The generated firmware sources: r2s-gen emits the pair for the layout's
# wrapper, and the build copies the pair, ignoring the wrapper.
stage="$out/stage"
gendir="$out/generated"
mkdir -p "$stage" "$gendir" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli generate \
  --config "$root/ports/common/r2s.yaml" --out "$gendir" --layout cmake || exit 1
cp "$gendir/r2s_generated.h" "$gendir/r2s_generated.c" "$stage/" || exit 1
mkdir -p "$stage/r2s" || exit 1
cp core/include/r2s/*.h "$stage/r2s/" || exit 1
cp core/src/*.c "$stage/" || exit 1
rm -f "$stage/test_reset.c"
cp ports/common/firmware.c ports/common/r2s_board.h ports/stm32/r2s_bluepill.c \
  ports/stm32/r2s_stm32_regs.h ports/stm32/stm32f103.ld "$stage/" || exit 1

# The core never includes the generated header, so the limits travel as -D
# flags read from it: the same set the cmake layout passes as definitions.
extras=$(PYTHONPATH="$root/gen" python3 - "$stage/r2s_generated.h" <<'EOF'
import sys

from r2s_gen import layouts
from r2s_gen.msgs import MessageError

try:
    defines = layouts.build_defines(open(sys.argv[1]).read(), "r2s_generated.h")
except (MessageError, OSError, UnicodeDecodeError) as error:
    print(f"r2s-gen: error: {error}", file=sys.stderr)
    raise SystemExit(1)
print(" ".join("-D" + define for define in defines))
EOF
) || exit 1
case "$extras" in
  *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
  *) echo "stm32 build: the extracted flags name no limits ($extras)" >&2; exit 1 ;;
esac
# The port feeds the core's receive ring from its USART1 interrupt. The
# ring must hold the wire form of one maximum frame (frame plus COBS and
# delimiter overhead) that can arrive during a blocking write. One slot
# stays empty, so the loop sizes past frame + 2 instead of stopping at it.
frame=$(printf '%s\n' "$extras" | grep -o 'R2S_MAX_FRAME=[0-9]*' | cut -d= -f2)
ring=32
while [ "$ring" -le "$((frame + 2))" ]; do
  ring=$((ring * 2))
done
extras="$extras -DR2S_WITH_RX_RING -DR2S_RX_RING_SIZE=$ring"
echo "stm32 build: limits $extras"
[ "$stage_only" = 1 ] && exit 0

cflags="-std=c99 -Os -ffunction-sections -fdata-sections -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wmissing-prototypes -Wundef"
specs="--specs=nano.specs --specs=nosys.specs"

# shellcheck disable=SC2086 # the flag strings split on purpose.
"$arm_gcc" -mcpu=cortex-m3 -mthumb $cflags $extras -I "$stage" \
  -T "$stage/stm32f103.ld" -nostartfiles $specs -Wl,--gc-sections,-Map,"$out/firmware.map" \
  $stage/firmware.c $stage/r2s_bluepill.c $stage/actions.c $stage/codec.c $stage/crc.c \
  $stage/error.c $stage/float.c $stage/framer.c $stage/log.c $stage/params.c $stage/rcobs.c $stage/rx.c \
  $stage/services.c $stage/session.c $stage/time.c $stage/topics.c $stage/tx.c \
  $stage/varint.c $stage/r2s_generated.c $stage/dispatch.c \
  -o "$out/firmware.elf" || exit 1
echo "stm32 build: firmware at $out"

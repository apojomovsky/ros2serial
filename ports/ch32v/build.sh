#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build the minimal CH32V firmware for both first-release parts from the
# vendored ch32fun base: startup, clock init and register definitions
# come from ch32fun.c and the family headers, the USART1 plus SysTick
# port glue stays ours. Each part compiles its own binary under
# OUT/<part>/: the CH32V003 with TARGET_MCU_LD=0, the CH32V002 with
# TARGET_MCU_LD=5, each linker script generated at build time from the
# vendored template the way ch32fun.mk generates it. No generated script
# is checked in. Builds go under R2S_BUILD_DIR, so the tree stays clean.
# Usage: build.sh [--part ch32v003|ch32v002] [--out DIR]
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/ch32v

part="all"
out=""
while [ "$#" -gt 0 ]; do
  case "$1" in
    --part)
      [ "$#" -ge 2 ] || { echo "ports/ch32v/build.sh: '--part' needs a value" >&2; exit 2; }
      part=$2
      shift 2
      ;;
    --out)
      [ "$#" -ge 2 ] || { echo "ports/ch32v/build.sh: '--out' needs a value" >&2; exit 2; }
      out=$2
      shift 2
      ;;
    -h|--help) echo "usage: ports/ch32v/build.sh [--part ch32v003|ch32v002] [--out DIR]" >&2; exit 0 ;;
    *) echo "ports/ch32v/build.sh: unknown option '$1'" >&2; exit 2 ;;
  esac
done
case "$part" in
  all|ch32v003|ch32v002) ;;
  *) echo "ports/ch32v/build.sh: unknown part '$part'" >&2; exit 2 ;;
esac
[ -n "$out" ] || out="$build/ch32v_minimal"

command -v riscv-none-elf-gcc >/dev/null 2>&1 || {
  echo "ports/ch32v/build.sh: riscv-none-elf-gcc not found; the dev image carries the toolchain pinned in ci/versions.env" >&2
  exit 1
}
pin=$(grep '^RISCV_XPACK_VERSION=' "$root/ci/versions.env" | cut -d= -f2)
[ -n "$pin" ] || {
  echo "ports/ch32v/build.sh: ci/versions.env names no RISCV_XPACK_VERSION" >&2
  exit 1
}
echo "ch32v build: toolchain riscv-none-elf-gcc ($pin)"

# The static pair for the example config, emitted once per build the way
# the Arduino bundle does: no generated sources are checked in for this
# firmware. Both parts share it, so it lands beside them, not inside one.
gen="$out/gen"
rm -rf "$gen"
mkdir -p "$gen" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli generate \
  --config "$root/examples/ch32v_minimal/r2s.yaml" \
  --out "$gen" --layout cmake || exit 1

# The core never includes the generated header, so the limits travel as -D
# flags read from it, the same set the cmake layout passes as definitions.
frame=$(grep -E '^#define R2S_MAX_FRAME[ \t]+[0-9]+u$' "$gen/r2s_generated.h" | awk '{ print $3 }' | tr -d 'u')
nest=$(grep -E '^#define R2S_MAX_NEST[ \t]+[0-9]+u$' "$gen/r2s_generated.h" | awk '{ print $3 }' | tr -d 'u')
[ -n "$frame" ] && [ -n "$nest" ] || {
  echo "ch32v build: the generated header names no frame or nesting limit" >&2
  exit 1
}
defines="-DR2S_WITH_CODEC -DR2S_MAX_FRAME=$frame -DR2S_MAX_NEST=$nest -DR2S_WITH_RX_RING"
# The ring must hold the wire form of one maximum frame (frame plus COBS
# and delimiter overhead) that can arrive during a blocking write. One slot
# stays empty, so the loop sizes past frame + 2 instead of stopping at it.
ring=32
while [ "$ring" -le "$((frame + 2))" ]; do
  ring=$((ring * 2))
done
defines="$defines -DR2S_RX_RING_SIZE=$ring"
if grep -E '^#define R2S_TOPIC_MAX_COUNT[ \t]+[0-9]+u$' "$gen/r2s_generated.h" >/dev/null; then
  count=$(grep -E '^#define R2S_TOPIC_MAX_COUNT[ \t]+[0-9]+u$' "$gen/r2s_generated.h" | awk '{ print $3 }' | tr -d 'u')
  defines="$defines -DR2S_TOPIC_MAX_COUNT=$count"
fi
echo "ch32v build: limits $defines"

# The QingKe V2A is RV32EC: embedded with compressed instructions. The
# V002 carries the multiply extension the pinned toolchain knows, the way
# ch32fun.mk selects it past GCC 13; both run the same 48 MHz system clock.
part_defs() {
  case "$1" in
    ch32v003) echo "-DCH32V003" ;;
    ch32v002) echo "-DCH32V002 -DCH32V00x=1" ;;
  esac
}
part_arch() {
  case "$1" in
    ch32v003) echo "-march=rv32ec -mabi=ilp32e" ;;
    ch32v002) echo "-march=rv32ec_zmmul -mabi=ilp32e" ;;
  esac
}
part_ld() {
  case "$1" in
    ch32v003) echo 0 ;;
    ch32v002) echo 5 ;;
  esac
}
part_mcu() {
  case "$1" in
    ch32v003) echo "CH32V003" ;;
    ch32v002) echo "CH32V002" ;;
  esac
}

build_part() {
  local name=$1 pdir="$out/$1" pobj="$out/$1/obj"
  local arch defs status=0

  # shellcheck disable=SC2086 # the part flags hold several words.
  defs=$(part_defs "$name")
  # shellcheck disable=SC2086 # the architecture holds two flags.
  arch=$(part_arch "$name")
  rm -rf "$pdir"
  mkdir -p "$pdir" "$pobj" || exit 1

  # One linker script per part, preprocessed from the vendored template
  # exactly as ch32fun.mk derives it. The memory-split define rides along
  # empty as in the makefile; only the LD==3 branch reads it. The script
  # lives in the build directory, never in the tree.
  riscv-none-elf-gcc -E -P -x c -DTARGET_MCU="$(part_mcu "$name")" \
    -DMCU_PACKAGE=1 -DTARGET_MCU_LD="$(part_ld "$name")" \
    -DTARGET_MCU_MEMORY_SPLIT= \
    "$root/ports/ch32v/ch32fun/ch32fun.ld" -o "$pdir/generated_$name.ld" || exit 1

  compile() {
    local src=$1
    local objname
    objname=$(basename "$src" .c)
    # The vendored header needs the GNU dialect (asm keyword, anonymous
    # unions), so the firmware compiles as gnu11 instead of c99.
    # shellcheck disable=SC2086 # defines, arch and defs hold several flags.
    riscv-none-elf-gcc -std=gnu11 -Os $arch -ffunction-sections -fdata-sections \
      -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow \
      -Wstrict-prototypes -Wmissing-prototypes -Wundef \
      $defines $defs \
      -I "$root/core/include" -I "$root/ports/ch32v" \
      -I "$root/ports/ch32v/ch32fun" -I "$gen" \
      -c "$src" -o "$pobj/$objname.o" || status=1
  }
  mapfile -t sources < <(printf '%s\n' "$root"/core/src/*.c | grep -v test_reset.c)
  for src in "${sources[@]}" "$gen/r2s_generated.c" \
    "$root/ports/ch32v/r2s_ch32v_port.c" "$root/examples/ch32v_minimal/main.c"; do
    compile "$src"
  done
  # The vendored base keeps its own style: it compiles clean without the
  # strict set above, the way ch32fun.mk never passes it either.
  # shellcheck disable=SC2086 # arch and defs hold several flags.
  riscv-none-elf-gcc -Os $arch -ffunction-sections -fdata-sections -Wall \
    $defs \
    -I "$root/ports/ch32v" -I "$root/ports/ch32v/ch32fun" \
    -c "$root/ports/ch32v/ch32fun/ch32fun.c" -o "$pobj/ch32fun.o" || status=1
  [ "$status" -eq 0 ] || { echo "ch32v build: compilation failed for $name" >&2; exit 1; }

  local elf="$pdir/ch32v_minimal.elf"
  mapfile -t objects < <(ls "$pobj"/*.o)
  # The vendored base provides its own libc bits (memset, printf), so the
  # link skips the toolchain startup and libraries the way ch32fun links.
  # shellcheck disable=SC2086 # the architecture holds two flags.
  riscv-none-elf-gcc $arch -nostdlib -static-libgcc -T "$pdir/generated_$name.ld" \
    -Wl,--gc-sections -Wl,-Map,"$pdir/ch32v_minimal.map" \
    "${objects[@]}" -lgcc -o "$elf" || exit 1
  [ -f "$elf" ] || { echo "ch32v build: no firmware at '$elf'" >&2; exit 1; }
  riscv-none-elf-size "$elf" || exit 1

  # The static firmware links the generated receive buffer and never the
  # runtime topic table, which only the runtime registration path carries.
  elf_has_symbol() {
    local want=$1
    local symbols

    symbols=$(riscv-none-elf-nm "$elf" 2>/dev/null || true)
    case $symbols in
    *"$want"*) return 0 ;;
    *) return 1 ;;
    esac
  }
  if ! elf_has_symbol r2s_rx_buf; then
    echo "ch32v build: the firmware links no receive buffer" >&2
    exit 1
  fi
  if elf_has_symbol r2s_runtime_topics; then
    echo "ch32v build: the firmware links the runtime topic table" >&2
    exit 1
  fi
  # The startup word-copy loop ends on _edata, so the linker keeps it word
  # aligned; an unaligned end would copy past the image instead of stopping.
  edata=$(riscv-none-elf-nm "$elf" 2>/dev/null | awk '$NF == "_edata" { print $1; exit }')
  [ -n "$edata" ] || { echo "ch32v build: no _edata symbol in the firmware" >&2; exit 1; }
  if [ $((16#$edata % 4)) -ne 0 ]; then
    echo "ch32v build: _edata ($edata) is not word aligned" >&2
    exit 1
  fi
  echo "ch32v build: firmware at $elf"
}

if [ "$part" = all ]; then
  build_part ch32v003
  build_part ch32v002
else
  build_part "$part"
fi

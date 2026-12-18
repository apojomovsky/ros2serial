#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build the simavr harness and its firmware images for the ATmega328P and the
# ATmega2560, then run the harness's tests. Builds go under R2S_BUILD_DIR, so
# the tree stays clean; the suite runs this script for E2E=avr.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/harness/simavr
# One lock for the harness build directory, held for the whole run: a direct
# run and a suite run of one tree must not write the same ELF and binary.
if [ -z "${R2S_SIMAVR_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_SIMAVR_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/tests/harness/simavr/run.sh" "$@"
fi

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: tests/harness/simavr/run.sh [--build-only]" >&2; exit 2; }

status=0
cc -std=c99 -Wall -Wextra -Werror -O2 -o "$build/r2s_simavr" tests/harness/simavr/r2s_simavr.c \
  -lsimavr -lelf || status=1
for mcu in atmega328p atmega2560; do
  for image in echo deep; do
    avr-gcc -mmcu="$mcu" -DF_CPU=16000000UL -Os -Wall -Wextra -Werror \
      -o "$build/$image-$mcu.elf" "tests/harness/simavr/${image}_firmware.c" || status=1
  done
  # The announce firmware links the core, so the topic table announces
  # through the same sources the host tests cover. Built twice from one
  # source: the flash image binds its PROGMEM table, the RAM image the same
  # table from RAM through the runtime entry points. The frame limit is a
  # build input no build may leave out (#640); these images exchange short
  # announce frames, so they take the 84-byte frame the harness's
  # transcripts were recorded at.
  mapfile -t core_sources < <(printf '%s\n' "$root"/core/src/*.c | grep -v test_reset.c)
  harness_frames=(-DR2S_MAX_FRAME=84)
  avr-gcc -mmcu="$mcu" -DF_CPU=16000000UL -Os -Wall -Wextra -Werror \
    "${harness_frames[@]}" -I "$root/core/include" \
    -o "$build/announce-$mcu.elf" tests/harness/simavr/announce_firmware.c "${core_sources[@]}" || status=1
  avr-gcc -mmcu="$mcu" -DF_CPU=16000000UL -Os -Wall -Wextra -Werror -DR2S_ANNOUNCE_RAM_TABLE \
    "${harness_frames[@]}" -I "$root/core/include" \
    -o "$build/announce-ram-$mcu.elf" tests/harness/simavr/announce_firmware.c \
    "${core_sources[@]}" || status=1
  # The rebind firmware links the same core, with the codec on so a host
  # frame on the trigger subscription reaches the dispatch that rebinds.
  avr-gcc -mmcu="$mcu" -DF_CPU=16000000UL -Os -Wall -Wextra -Werror -DR2S_WITH_CODEC \
    "${harness_frames[@]}" -I "$root/core/include" \
    -o "$build/rebind-$mcu.elf" tests/harness/simavr/rebind_firmware.c \
    "${core_sources[@]}" || status=1
  # The param firmware links the same core with the parameters channel, so
  # its float64 parameter declares and sets at the build's double width.
  avr-gcc -mmcu="$mcu" -DF_CPU=16000000UL -Os -Wall -Wextra -Werror -DR2S_WITH_PARAMS \
    "${harness_frames[@]}" -I "$root/core/include" \
    -o "$build/param-$mcu.elf" tests/harness/simavr/param_firmware.c "${core_sources[@]}" || status=1
done
# The runtime firmware uses the C++ runtime API, so it needs the bundle's
# message headers, the runtime layer and the core. The bundle is staged
# here, the way a board's library is staged, so the firmware compiles
# against the same headers the Arduino library ships. The C sources are
# compiled with the C compiler and linked with the C++ ones, as the
# Arduino build does.
rstage="$build/runtime"
rm -rf "$rstage"
mkdir -p "$rstage/src/r2s" "$rstage/obj" || status=1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$rstage" || status=1
cp "$root"/cpp/include/r2s/runtime.hpp "$root"/cpp/include/r2s/dispatch.hpp \
  "$root"/cpp/include/r2s/registry.hpp "$rstage/src/r2s/" || status=1
cp "$root"/core/include/r2s/*.h "$rstage/src/r2s/" || status=1
cp "$root"/cpp/src/runtime.cpp "$rstage/" || status=1
mapfile -t core_sources < <(printf '%s\n' "$root"/core/src/*.c | grep -v test_reset.c)
runtime_flags=(-DF_CPU=16000000UL -Os -Wall -Wextra -Werror
  -DR2S_WITH_CODEC -DR2S_MAX_FRAME=325 -DR2S_MAX_NEST=3
  -I "$rstage/src" -I "$root/core/include")
# The objects are built per MCU: the two chips have different architectures,
# so one set cannot serve both links.
for mcu in atmega328p atmega2560; do
  objdir="$rstage/obj-$mcu"
  mkdir -p "$objdir" || status=1
  for source in "${core_sources[@]}" "$rstage/src/r2s_bundled.c"; do
    avr-gcc -mmcu="$mcu" "${runtime_flags[@]}" -c "$source" -o "$objdir/$(basename "$source" .c).o" || status=1
  done
  avr-g++ -mmcu="$mcu" "${runtime_flags[@]}" -std=gnu++11 -c "$rstage/runtime.cpp" -o "$objdir/runtime.o" || status=1
  avr-g++ -mmcu="$mcu" "${runtime_flags[@]}" -std=gnu++11 \
    -o "$build/runtime-$mcu.elf" tests/harness/simavr/runtime_firmware.cpp \
    "$objdir/"*.o || status=1
done
# The static firmware uses the static C++ API over an R2S_TOPICS list: the
# rows expand to the global objects, so no runtime registration links in.
# The bundle is staged the same way, so the message headers and the bundled
# tables match the runtime image's, and the same flags build the objects.
sstage="$build/static"
rm -rf "$sstage"
mkdir -p "$sstage/src/r2s" "$sstage/obj" || status=1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$sstage" || status=1
cp "$root"/core/include/r2s/*.h "$sstage/src/r2s/" || status=1
mapfile -t core_sources < <(printf '%s\n' "$root"/core/src/*.c | grep -v test_reset.c)
static_flags=(-DF_CPU=16000000UL -Os -Wall -Wextra -Werror
  -DR2S_WITH_CODEC -DR2S_MAX_FRAME=325 -DR2S_MAX_NEST=3
  -I "$sstage/src" -I "$root/core/include")
# The objects are built per MCU: the two chips have different architectures,
# so one set cannot serve both links.
for mcu in atmega328p atmega2560; do
  objdir="$sstage/obj-$mcu"
  mkdir -p "$objdir" || status=1
  for source in "${core_sources[@]}" "$sstage/src/r2s_bundled.c"; do
    avr-gcc -mmcu="$mcu" "${static_flags[@]}" -c "$source" -o "$objdir/$(basename "$source" .c).o" || status=1
  done
  avr-g++ -mmcu="$mcu" "${static_flags[@]}" -std=gnu++11 \
    -o "$build/static-$mcu.elf" tests/harness/simavr/static_firmware.cpp \
    "$objdir/"*.o || status=1
done
if [ "$status" -ne 0 ]; then
  echo "the simavr harness or its firmware did not build" >&2
  exit 1
fi
[ "$build_only" = 1 ] && exit 0

R2S_SIMAVR_BIN="$build/r2s_simavr" R2S_SIMAVR_FW="$build" python3 -m pytest tests/harness/simavr -q

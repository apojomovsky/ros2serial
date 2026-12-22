#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Install-and-build gate for the PlatformIO layout (X7): installs the pinned
# PlatformIO Core, the pinned Atmel AVR platform and the pinned community
# CH32V platform into a cache directory, never into the dev image, stages the
# platformio layout with the core and the port glue as one library per
# example, then builds the pio_hello sketch for Uno and Mega with `pio ci`
# and the ch32v_pio example for both first-release parts with `pio run`.
# The manifests carry the frame limits as build flags, so the firmware names
# no extra defines apart from the receive ring the ch32v ini turns on.
# Builds and installs go under R2S_BUILD_DIR and the cache directory, so the
# tree stays clean.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/examples
# One lock for the examples build directory, held for the whole run: a direct
# run and a suite run of one tree must not write the same ELF at once.
if [ -z "${R2S_EXAMPLES_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_EXAMPLES_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/scripts/build-examples-pio.sh" "$@"
fi
mkdir -p "$build" || exit 1

boards=()
lib=""
stage_only=""
while [ $# -gt 0 ]; do
  case "$1" in
    --board)
      [ -n "${2:-}" ] || { echo "build-examples-pio: --board needs a value" >&2; exit 1; }
      boards+=("$2")
      shift 2
      ;;
    --board=*)
      boards+=("${1#--board=}")
      shift
      ;;
    --lib)
      [ -n "${2:-}" ] || { echo "build-examples-pio: --lib needs a value" >&2; exit 1; }
      lib="$2"
      shift 2
      ;;
    --lib=*)
      lib="${1#--lib=}"
      shift
      ;;
    --stage-only)
      stage_only=1
      shift
      ;;
    *)
      echo "build-examples-pio: unknown option '$1'" >&2
      exit 1
      ;;
  esac
done
[ "${#boards[@]}" -gt 0 ] || boards=(uno mega)
[ -n "$lib" ] || lib="$build/pio-stage"

# The board names the sketch selects and the PlatformIO board ID it builds.
board_id() {
  case "$1" in
    uno) printf 'uno' ;;
    mega) printf 'megaatmega2560' ;;
    *)
      echo "build-examples-pio: unknown board '$1' (known: uno, mega)" >&2
      return 1
      ;;
  esac
}

versions=${R2S_VERSIONS_ENV:-"$root/ci/versions.env"}
pin=$(grep '^PLATFORMIO_VERSION=' "$versions" 2>/dev/null | cut -d= -f2)
[ -n "$pin" ] || {
  echo "build-examples-pio: $versions names no PLATFORMIO_VERSION" >&2
  exit 1
}
platform_pin=$(grep '^PLATFORMIO_ATMELAVR_VERSION=' "$versions" 2>/dev/null | cut -d= -f2)
[ -n "$platform_pin" ] || {
  echo "build-examples-pio: $versions names no PLATFORMIO_ATMELAVR_VERSION" >&2
  exit 1
}
# The community CH32V platform keeps no releases, so its pin is a commit.
ch32v_pin=$(grep '^PLATFORMIO_CH32V_PLATFORM_COMMIT=' "$versions" 2>/dev/null | cut -d= -f2)
[ -n "$ch32v_pin" ] || {
  echo "build-examples-pio: $versions names no PLATFORMIO_CH32V_PLATFORM_COMMIT" >&2
  exit 1
}
ch32v_platform="https://github.com/Community-PIO-CH32V/platform-ch32v.git"

# Every board name resolves before anything stages or installs, so a
# misspelled board fails fast instead of after the downloads.
ids=()
for board in "${boards[@]}"; do
  ids+=("$(board_id "$board")") || exit 1
done

# The staged library: the generated platformio layout, the core and the
# Arduino port glue. The manifest's build flags reach the compile, so the
# sketch keeps no --build-property flag string.
stage="$lib"
rm -rf "$stage"
mkdir -p "$stage/src/r2s" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli generate --layout platformio \
  --config "$root/examples/pio_hello/r2s.yaml" --out "$stage" || exit 1
cp core/include/r2s/*.h "$stage/src/r2s/" || exit 1
cp core/src/*.c "$stage/src/" || exit 1
rm -f "$stage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$stage/src/" || exit 1
# A flag string without the limits would compile a firmware that silently
# ignores every subscription or refuses its own table, so every value must
# be present and non-empty.
extras=$(python3 - "$stage/library.json" <<'EOF'
import json
import sys

try:
    flags = json.load(open(sys.argv[1], encoding='utf-8'))['build']['flags']
except (OSError, ValueError, KeyError, TypeError) as error:
    print(f'build-examples-pio: the staged library.json names no build flags ({error})')
    raise SystemExit(1)
print(' '.join(flags))
EOF
) || exit 1
case "$extras" in
  *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
  *)
    echo "build-examples-pio: the staged flags name no limits ($extras)" >&2
    exit 1
    ;;
esac
echo "build-examples-pio flags: $extras"

# The CH32V project: the example's own platformio.ini with one env per
# first-release part, the generated platformio layout as a project library,
# the core, the CH32V port glue and the ch32fun configuration beside them.
# A project copy builds under R2S_BUILD_DIR, so the tree stays clean.
ch32v_project="$build/ch32v_pio"
ch32v_lib="$ch32v_project/lib/r2s"
rm -rf "$ch32v_project"
cp -R "$root/examples/ch32v_pio" "$ch32v_project" || exit 1
mkdir -p "$ch32v_lib/src/r2s" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli generate --layout platformio \
  --config "$root/examples/ch32v_pio/r2s.yaml" --out "$ch32v_lib" || exit 1
cp core/include/r2s/*.h "$ch32v_lib/src/r2s/" || exit 1
cp core/src/*.c "$ch32v_lib/src/" || exit 1
rm -f "$ch32v_lib/src/test_reset.c"
cp ports/ch32v/r2s_ch32v_port.c ports/ch32v/r2s_ch32v_port.h "$ch32v_lib/src/" || exit 1
cp ports/ch32v/funconfig.h "$ch32v_project/src/" || exit 1
ch32v_extras=$(python3 - "$ch32v_lib/library.json" <<'EOF'
import json
import sys

try:
    flags = json.load(open(sys.argv[1], encoding='utf-8'))['build']['flags']
except (OSError, ValueError, KeyError, TypeError) as error:
    print(f'build-examples-pio: the staged ch32v library.json names no build flags ({error})')
    raise SystemExit(1)
print(' '.join(flags))
EOF
) || exit 1
case "$ch32v_extras" in
  *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
  *)
    echo "build-examples-pio: the staged ch32v flags name no limits ($ch32v_extras)" >&2
    exit 1
    ;;
esac
echo "build-examples-pio ch32v flags: $ch32v_extras"
if [ -n "$stage_only" ]; then
  exit 0
fi

# PlatformIO installs into the cache directory, never into the image: the
# first run downloads Core and the AVR platform, later runs reuse them, and
# CI restores the directory from its cache. R2S_PIO_BIN points the gate at
# a binary under test instead.
data_dir=${R2S_PIO_DATA_DIR:-${R2S_CACHE_DIR:-$HOME/.cache/ros2serial}/platformio}
if [ -n "${R2S_PIO_BIN:-}" ]; then
  pio="$R2S_PIO_BIN"
else
  venv="$data_dir/venv"
  if [ ! -x "$venv/bin/pio" ] || ! grep -q "version $pin" < <("$venv/bin/pio" --version 2>/dev/null); then
    rm -rf "$venv"
    python3 -m venv "$venv" || exit 1
    "$venv/bin/pip" install -q "platformio==$pin" || exit 1
  fi
  pio="$venv/bin/pio"
fi
export PLATFORMIO_CORE_DIR="$data_dir/core"
mkdir -p "$PLATFORMIO_CORE_DIR" || exit 1
"$pio" pkg install --global --platform "atmelavr@$platform_pin" || exit 1
"$pio" pkg install --global --platform "$ch32v_platform#$ch32v_pin" || exit 1

status=0
out="$build/pio"
mkdir -p "$out" || exit 1
# `pio ci` assembles a project under --build-dir and, with --keep-build-dir,
# leaves every board's firmware there; without it the project is temporary
# and the gate could not name the artifact it proved.
# shellcheck disable=SC2207 # one --board flag per resolved id.
board_flags=($(printf -- '--board=%s ' "${ids[@]}"))
# A previous run's objects would skip the compile and with it the proof,
# so the build starts clean; verbose, so the log names the compile flags
# the gate then checks.
rm -rf "$out/.pio" "$out/build.log"
(cd "$out" && "$pio" ci --verbose --lib="$stage" "${board_flags[@]}" --build-dir="$out" \
  --keep-build-dir "$root/examples/pio_hello/pio_hello.ino" 2>&1 | tee "$out/build.log") || status=1
for index in "${!boards[@]}"; do
  if [ ! -f "$out/.pio/build/${ids[$index]}/firmware.elf" ]; then
    echo "build-examples-pio (${boards[$index]}): the build left no firmware.elf" >&2
    status=1
  fi
done
# The core headers fall back to default limits when a define never arrives,
# which still links: every staged flag must appear in a compile line.
# shellcheck disable=SC2086 # the flags are -D words by construction.
for flag in $extras; do
  grep -q -F -- "$flag" "$out/build.log" || {
    echo "build-examples-pio: the firmware build never compiled $flag" >&2
    status=1
  }
done

# The CH32V example builds both first-release envs from its own ini: the
# platform the install above pinned, the ch32fun framework, the staged
# library and the ring defines the ini carries. Verbose, so the log names
# the compile flags the gate then checks.
ch32v_envs="ch32v003 ch32v002"
# shellcheck disable=SC2086,SC2207 # env names are single words; one flag pair per env.
ch32v_flags=($(for env in $ch32v_envs; do printf -- '-e %s ' "$env"; done))
(cd "$ch32v_project" && "$pio" run --verbose "${ch32v_flags[@]}" \
  2>&1 | tee "$build/ch32v-build.log") || status=1
# shellcheck disable=SC2086 # the env names hold single words.
for env in $ch32v_envs; do
  if [ ! -f "$ch32v_project/.pio/build/$env/firmware.elf" ]; then
    echo "build-examples-pio ($env): the build left no firmware.elf" >&2
    status=1
  fi
done
# The staged manifest flags plus the ring defines the ini carries must all
# reach a compile line; the port glue refuses to compile without the ring,
# but the limit defines would silently fall back instead.
# shellcheck disable=SC2086 # the flags are -D words by construction.
for flag in $ch32v_extras -DR2S_WITH_RX_RING -DR2S_RX_RING_SIZE=64; do
  grep -q -F -- "$flag" "$build/ch32v-build.log" || {
    echo "build-examples-pio: the ch32v build never compiled $flag" >&2
    status=1
  }
done

exit "$status"

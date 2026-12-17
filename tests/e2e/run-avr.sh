#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The avr end-to-end suite: scenarios 1 to 4 against the slice sketch,
# scenarios 6, 7, 9 and 10 on one board under the first RMW only, scenario
# 12 against the flood sketch, scenario 14 against the service example,
# scenario 16 against the action slice, and scenarios 17 to 19 against the
# custom-interface firmware, its runtime counterpart and the custom X-macro
# sketch, on an emulated Uno and Mega, plus the baud matrix (the scenario 2
# flow gates per baud per board) under the first RMW only. It stages the
# Arduino library at build time, compiles the sketches for both boards with
# burst-sized serial rings, and runs every scenario under each RMW. Builds
# go under R2S_BUILD_DIR, so the tree stays clean; the suite runs this
# script for E2E=avr. R2S_RMWS, R2S_E2E_BOARDS and R2S_E2E_BAUDS narrow their
# loops for a quicker iteration, and R2S_E2E_AVR_SHARD=i/n runs one CI leg's
# share of the scenario files (tests/e2e/avr-shard.sh).
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/e2e/avr
# One isolation slot per run: a leased DDS domain and Zenoh router port, so
# concurrent suites never share a domain. Held for the whole run, exactly
# like the build lock below.
if [ -z "${R2S_E2E_LEASED:-}" ]; then
  exec env R2S_E2E_LEASED=1 bash "$root/scripts/e2e-lease.sh" bash "$root/tests/e2e/run-avr.sh" "$@"
fi
# One lock for the e2e build directory, held for the entire run: a direct run
# and a suite run of one tree must not write the same binaries.
if [ -z "${R2S_E2E_AVR_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_E2E_AVR_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/tests/e2e/run-avr.sh" "$@"
fi
mkdir -p "$build" || exit 1
# One log per scenario file, so a failure that prints no FAIL line still
# leaves its own output behind for the report below to name.
mkdir -p "$build/scenario-logs" || exit 1
# shellcheck source=tests/e2e/rerun-scenario.sh
source "$root/tests/e2e/rerun-scenario.sh"
# Every recovered flake lands here, one tag per line, for the job upload.
flakes_log=$build/flakes.txt
: > "$flakes_log" || exit 1

build_only=0
if [ "${1:-}" = --build-only ]; then build_only=1; shift; fi
[ "$#" -eq 0 ] || { echo "usage: tests/e2e/run-avr.sh [--build-only]" >&2; exit 2; }
# shellcheck source=tests/e2e/avr-shard.sh
source "$root/tests/e2e/avr-shard.sh"
r2s_avr_shard_check || exit 2

# The harness binary the scenarios spawn: the simavr script builds it with
# --build-only and skips its own tests, which the suite runs separately.
bash tests/harness/simavr/run.sh --build-only || exit 1
sim_build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/harness/simavr
export R2S_SIMAVR_BIN=$sim_build/r2s_simavr

# The Arduino library is staged at build time: the bundle carries the sketch
# list's descriptors and the port glue, the core joins it here, so no bytes
# live twice in the repository and nothing can drift.
stage="$build/avr_slice"
rm -rf "$stage"
mkdir -p "$stage/src/r2s" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$stage" || exit 1
cp core/include/r2s/*.h "$stage/src/r2s/" || exit 1
cp core/src/*.c "$stage/src/" || exit 1
rm -f "$stage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$stage/src/" || exit 1
# The action registry joins the staged library: the slice serves spin, so it
# needs the layer beside the core. Without the actions flag the source stays
# an empty translation unit, so the flood sketch below links unchanged.
cp cpp/include/r2s/action.hpp cpp/include/r2s/dispatch.hpp cpp/include/r2s/registry.hpp \
  "$stage/src/r2s/" || exit 1
cp cpp/src/action.cpp "$stage/src/" || exit 1
# The example sketches build against their own runtime library stage: the
# bundle plus the core, the port glue and the runtime layers, staged the
# same way scripts/build-examples.sh stages them. It stays separate from
# the slice stage above so the runtime registry never links into the slice
# or flood firmware.
exstage="$build/avr_examples"
rm -rf "$exstage"
mkdir -p "$exstage/src/r2s" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$exstage" || exit 1
cp core/include/r2s/*.h "$exstage/src/r2s/" || exit 1
cp core/src/*.c "$exstage/src/" || exit 1
rm -f "$exstage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$exstage/src/" || exit 1
cp cpp/include/r2s/runtime.hpp cpp/include/r2s/dispatch.hpp cpp/include/r2s/service.hpp \
  cpp/include/r2s/registry.hpp "$exstage/src/r2s/" || exit 1
cp cpp/src/runtime.cpp cpp/src/service.cpp "$exstage/src/" || exit 1
# The core never includes the bundled header, so the limits travel as -D
# flags read from it: the same set the cmake layout passes as definitions.
# A library sets none of its own flags on this toolchain, hence --build-property.
extras=$(PYTHONPATH="$root/gen" python3 - "$stage/src/r2s_bundled.h" <<'EOF'
import sys

from r2s_gen import layouts
from r2s_gen.msgs import MessageError

try:
    defines = layouts.build_defines(open(sys.argv[1]).read(), "src/r2s_bundled.h")
except (MessageError, OSError) as error:
    print(f"r2s-gen: error: {error}", file=sys.stderr)
    raise SystemExit(1)
print(" ".join("-D" + define for define in defines))
EOF
) || exit 1
# A flag string without the limits would compile a firmware that silently
# ignores every subscription or refuses its own table, so every value must
# be present and non-empty.
case "$extras" in
    *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
    *)
        echo "run-avr: the extracted flags name no limits ($extras)" >&2
        exit 1
        ;;
esac
# Burst-sized rings (R10): 256 bytes is the practical choice, holding
# several slice frames in each direction, so a burst the slice can send
# neither overruns the RX ring nor stalls the loop on a full TX ring.
# One slice image per matrix baud: the sketch baud travels as R2S_BAUD, and
# 250000 stays out because the bridge has no termios constant for it (#426).
bauds=${R2S_E2E_BAUDS:-"115200 500000 1000000"}
for baud in $bauds; do
  case "$baud" in
    115200 | 500000 | 1000000) ;;
    *)
      echo "run-avr: unsupported baud $baud (want 115200, 500000 or 1000000)" >&2
      exit 1
      ;;
  esac
done
serial_flags="-DSERIAL_RX_BUFFER_SIZE=256 -DSERIAL_TX_BUFFER_SIZE=256"
# The action slice rebuilds the same rings at 192 bytes: the 128-byte frame
# cap below leaves the Uno short of stack beside the action buffers, and 192
# bytes still hold a full max frame with room for small control frames.
slice_serial_flags="-DSERIAL_RX_BUFFER_SIZE=192 -DSERIAL_TX_BUFFER_SIZE=192"
mkdir -p "$build/fw" || exit 1
# Scenarios 1 to 4 run the default baud under its legacy file name, so the
# 115200 image builds even when the matrix narrows past it.
build_bauds=$bauds
case " $build_bauds " in
  *" 115200 "*) ;;
  *) build_bauds="115200 $build_bauds" ;;
esac
for baud in $build_bauds; do
  for board in uno mega; do
    mcu=atmega328p
    [ "$board" = mega ] && mcu=atmega2560
    out="$build/fw/$board-$baud"
    # The slice serves the spin action: the bundled flags leave the channel
    # out, so its compile adds the flag the way the action example does. The
    # 325-byte bundle frames would leave the Uno no room beside the action
    # retry and encode buffers, so the slice caps the frame at what its own
    # traffic needs: the LookupTransform result is the largest frame it
    # sends, far below the bundle's joint-heavy worst case, which the slice
    # never announces. One action is all the slice serves.
    # Scenario 9 reads the slice's log lines on /rosout, so the slice
    # builds with the log channel; the other scenarios never observe
    # /rosout, so the lines ride alongside their traffic unnoticed.
    slice_flags="-DR2S_WITH_ACTIONS -DR2S_WITH_LOG -DR2S_MAX_FRAME=128 -DR2S_ACTION_MAX_COUNT=1"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --build-property "compiler.c.extra_flags=$extras $slice_flags" \
      --build-property "compiler.cpp.extra_flags=$slice_serial_flags -DR2S_BAUD=$baud $slice_flags" \
      --library "$stage" --output-dir "$out" tests/e2e/avr_slice || exit 1
    avr-size "$out/avr_slice.ino.elf" || exit 1
    mv "$out/avr_slice.ino.elf" "$build/fw/slice-$mcu-$baud.elf" || exit 1
    # Scenarios 1 to 4 run the default baud under its legacy file name.
    if [ "$baud" = 115200 ]; then
      cp "$build/fw/slice-$mcu-$baud.elf" "$build/fw/slice-$mcu.elf" || exit 1
    fi
  done
done
# The flood sketch is scenario 12's alone: its per-tick TX budget lives in
# the test-only port hook, armed by the sketch, so the slice build above
# stays exactly what scenarios 1 to 11 run.
for board in uno mega; do
  mcu=atmega328p
  [ "$board" = mega ] && mcu=atmega2560
  out="$build/fw/$board-flood"
  arduino-cli compile --fqbn "arduino:avr:$board" \
    --build-property "compiler.c.extra_flags=$extras" \
    --build-property "compiler.cpp.extra_flags=$serial_flags -DR2S_TEST_TX_CAP=16" \
    --library "$stage" --output-dir "$out" tests/e2e/avr_flood || exit 1
  avr-size "$out/avr_flood.ino.elf" || exit 1
  mv "$out/avr_flood.ino.elf" "$build/fw/flood-$mcu.elf" || exit 1
done
# Scenario 14 drives the service example itself, with the same channel
# flags scripts/build-examples.sh compiles it with. It runs the default
# baud only: the baud matrix walks the slice flow, not the example.
svex="$extras -DR2S_WITH_SERVICES -DR2S_MAX_FRAME=64"
for board in uno mega; do
  mcu=atmega328p
  [ "$board" = mega ] && mcu=atmega2560
  out="$build/fw/$board-service"
  arduino-cli compile --fqbn "arduino:avr:$board" \
    --build-property "compiler.c.extra_flags=$svex" \
    --build-property "compiler.cpp.extra_flags=$svex" \
    --library "$exstage" --output-dir "$out" examples/arduino_service || exit 1
  avr-size "$out/arduino_service.ino.elf" || exit 1
  mv "$out/arduino_service.ino.elf" "$build/fw/service-$mcu.elf" || exit 1
done
# Scenario 17 drives the custom-type example: the generated static API built
# by CMake from the example interface package beside it, so the types on the
# wire are the package's own. The package is a ROS package, so its colcon
# build waits for the ROS environment below; the firmware builds here with
# the rest.
custom_src="$root/examples/r2s_examples"
for board in uno mega; do
  mcu=atmega328p
  [ "$board" = mega ] && mcu=atmega2560
  custom_out="$build/custom-$board"
  rm -rf "$custom_out"
  mkdir -p "$custom_out" || exit 1
  PYTHONPATH="$root/gen" python3 -m r2s_gen.cli generate \
    --config "$custom_src/custom_firmware/r2s.yaml" --msg-path "$root/examples" \
    --out "$custom_out/gen" --layout cmake || exit 1
  cmake -S "$custom_src/custom_firmware" -B "$custom_out/build" \
    --toolchain "$custom_src/custom_firmware/avr-toolchain.cmake" \
    -DR2S_MCU="$mcu" -DR2S_GENERATED_DIR="$custom_out/gen" || exit 1
  cmake --build "$custom_out/build" || exit 1
  avr-size "$custom_out/build/custom_firmware.elf" || exit 1
  cp "$custom_out/build/custom_firmware.elf" "$build/fw/custom-$mcu.elf" || exit 1
done
# Scenario 18 drives the same interface package through the runtime route:
# r2s-gen emits a type library carrying the three types, and the sketch
# names them through r2s::Publisher, r2s::Service and r2s::action::Server.
# The action entity and its traits come from that library, so the sketch
# hand-writes neither. The counts and the frame are capped: the runtime
# tables and the action, service and topic records are sized for the worst
# case, and the Uno has to hold them beside the sketch's own buffers.
runtime_custom_stage="$build/runtime_custom"
rm -rf "$runtime_custom_stage"
mkdir -p "$runtime_custom_stage/src/r2s" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli types \
  r2s_examples/msg/SensorReading r2s_examples/srv/Calibrate \
  r2s_examples/action/Run \
  --msg-path "$root/examples" \
  --bound r2s_examples/srv/Calibrate_Response.note=16 \
  --bound r2s_examples/action/Run_Result.note=16 \
  --layout arduino --out "$runtime_custom_stage" || exit 1
cp core/include/r2s/*.h "$runtime_custom_stage/src/r2s/" || exit 1
cp core/src/*.c "$runtime_custom_stage/src/" || exit 1
rm -f "$runtime_custom_stage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h \
  "$runtime_custom_stage/src/" || exit 1
cp cpp/include/r2s/runtime.hpp cpp/include/r2s/dispatch.hpp cpp/include/r2s/action.hpp \
  cpp/include/r2s/service.hpp cpp/include/r2s/registry.hpp "$runtime_custom_stage/src/r2s/" || exit 1
cp cpp/src/runtime.cpp cpp/src/action.cpp cpp/src/service.cpp \
  "$runtime_custom_stage/src/" || exit 1
# The library's own limits travel as -D flags, read the same way the slice's
# are, since a library sets none of its own on this toolchain.
rc_extras=$(PYTHONPATH="$root/gen" python3 - "$runtime_custom_stage/src/r2s_bundled.h" <<'EOF'
import sys

from r2s_gen import layouts
from r2s_gen.msgs import MessageError

try:
    defines = layouts.build_defines(open(sys.argv[1]).read(), "src/r2s_bundled.h")
except (MessageError, OSError, UnicodeDecodeError) as error:
    print(f"r2s-gen: error: {error}", file=sys.stderr)
    raise SystemExit(1)
print(" ".join("-D" + define for define in defines))
EOF
) || exit 1
# The frame is the one limit this build overrides, so the library's own value
# comes out of the flag list first: restating it would only redefine the
# macro. A 64-byte frame is what the Uno holds, since three frame-sized
# buffers live in the cores and this sketch carries the topic, service and
# action registries at once; the one-per-kind counts below are the rest of
# that budget.
rc_limit_flags=""
for flag in $rc_extras; do
  case "$flag" in
  -DR2S_MAX_FRAME=*) ;;
  *) rc_limit_flags="$rc_limit_flags $flag" ;;
  esac
done
rc_flags="$rc_limit_flags -DR2S_WITH_ACTIONS -DR2S_WITH_SERVICES -DR2S_MAX_FRAME=64"
rc_flags="$rc_flags -DR2S_TOPIC_MAX_COUNT=1 -DR2S_SERVICE_MAX_COUNT=1 -DR2S_ACTION_MAX_COUNT=1"
for board in uno mega; do
  mcu=atmega328p
  [ "$board" = mega ] && mcu=atmega2560
  out="$build/fw/$board-runtime-custom"
  rm -rf "$out"
  arduino-cli compile --fqbn "arduino:avr:$board" \
    --build-property "compiler.c.extra_flags=$rc_flags" \
    --build-property "compiler.cpp.extra_flags=$rc_flags" \
    --library "$runtime_custom_stage" --output-dir "$out" \
    tests/e2e/avr_runtime_custom || exit 1
  avr-size "$out/avr_runtime_custom.ino.elf" || exit 1
  cp "$out/avr_runtime_custom.ino.elf" "$build/fw/custom_runtime-$mcu.elf" || exit 1
done
# Scenario 19 drives the same interface package through the X-macro route:
# the sketch names the package's message in an R2S_TOPICS row, and
# `r2s-gen types` emits the library beside it from the package, not from the
# bundled snapshot. The stage is the typed library, the core, the port glue
# and the sketch, so nothing here is a generated topic table.
xmstage="$build/avr_xmacro_custom"
rm -rf "$xmstage"
mkdir -p "$xmstage/src/r2s" || exit 1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli types \
  r2s_examples/msg/SensorReading --msg-path "$root/examples" \
  --layout arduino --out "$xmstage" || exit 1
cp core/include/r2s/*.h "$xmstage/src/r2s/" || exit 1
cp core/src/*.c "$xmstage/src/" || exit 1
rm -f "$xmstage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$xmstage/src/" || exit 1
xm_extras=$(PYTHONPATH="$root/gen" python3 - "$xmstage/src/r2s_bundled.h" <<'EOF'
import sys

from r2s_gen import layouts
from r2s_gen.msgs import MessageError

try:
    defines = layouts.build_defines(open(sys.argv[1]).read(), "src/r2s_bundled.h")
except (MessageError, OSError, UnicodeDecodeError) as error:
    print(f"r2s-gen: error: {error}", file=sys.stderr)
    raise SystemExit(1)
print(" ".join("-D" + define for define in defines))
EOF
) || exit 1
case "$xm_extras" in
    *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
    *)
        echo "run-avr: the custom X-macro flags name no limits ($xm_extras)" >&2
        exit 1
        ;;
esac
for board in uno mega; do
  mcu=atmega328p
  [ "$board" = mega ] && mcu=atmega2560
  xm_out="$build/xmacro_custom-$board"
  arduino-cli compile --fqbn "arduino:avr:$board" \
    --build-property "compiler.c.extra_flags=$xm_extras" \
    --build-property "compiler.cpp.extra_flags=$xm_extras" \
    --library "$xmstage" --output-dir "$xm_out" examples/arduino_xmacro_custom || exit 1
  avr-size "$xm_out/arduino_xmacro_custom.ino.elf" || exit 1
  mv "$xm_out/arduino_xmacro_custom.ino.elf" "$build/fw/custom_xmacro-$mcu.elf" || exit 1
done
export R2S_E2E_AVR_FW=$build/fw
[ "$build_only" = 1 ] && exit 0

# The painted peaks the scenarios record, one entry per firmware image,
# merged to the max across scenarios and RMW legs. Reset every run, so a
# stale peak from an older firmware can never leak into the table.
export R2S_E2E_AVR_STACK_OUT=$build/measured-stack.json
echo '{}' >"$R2S_E2E_AVR_STACK_OUT" || exit 1

# The static figures beside the peaks need .su files, which avr-gcc does
# not write under the shipped link-time optimized flags, so each e2e
# firmware is rebuilt without LTO under stack-fw/, the same pattern
# scripts/build-examples.sh uses for its stack/ dir. Same sources and
# flags, only the optimizer differs, and the table names which binary
# each column comes from.
for flavor in slice flood service; do
  # The slice and flood sketches live in tests/e2e and link the slice
  # stage; the service example lives in examples and links the runtime
  # stage with its channel flags, the same split the firmware builds
  # above use.
  sketch=avr_slice
  skdir=tests/e2e
  sklib=$stage
  cflags="$extras -fno-lto -fstack-usage"
  cppflags="$serial_flags -fno-lto -fstack-usage"
  case "$flavor" in
  slice)
    # Same slice action flags as the firmware build above, so the static
    # figures describe the shipped binary.
    cflags="$extras -fno-lto -fstack-usage $slice_flags"
    cppflags="$slice_serial_flags -fno-lto -fstack-usage $slice_flags"
    ;;
  flood)
    sketch=avr_flood
    cppflags="$cppflags -DR2S_TEST_TX_CAP=16"
    ;;
  service)
    sketch=arduino_service
    skdir=examples
    sklib=$exstage
    cflags="$svex -fno-lto -fstack-usage"
    cppflags="$svex -fno-lto -fstack-usage"
    ;;
  esac
  for board in uno mega; do
    mcu=atmega328p
    [ "$board" = mega ] && mcu=atmega2560
    label="$flavor-$mcu"
    sw="$build/stack-fw/$label"
    rm -rf "$sw"
    mkdir -p "$sw" || exit 1
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --build-property "compiler.c.extra_flags=$cflags" \
      --build-property "compiler.cpp.extra_flags=$cppflags" \
      --build-property "compiler.c.elf.extra_flags=-fno-lto" \
      --library "$sklib" --build-path "$sw" "$skdir/$sketch" || exit 1
    mv "$sw/$sketch.ino.elf" "$sw/$label.elf" || exit 1
  done
done
PYTHONPATH="$root/tools" python3 - "$build/stack-fw" "$build/static-stack.json" <<'EOF' || exit 1
import json
import sys
from pathlib import Path

import stack_report

root, out = Path(sys.argv[1]), Path(sys.argv[2])
statics = {}
for entry in sorted(root.iterdir()):
    if not entry.is_dir():
        continue
    elfs = sorted(entry.glob("*.elf"))
    if len(elfs) != 1:
        print(f"run-avr: {entry} holds no single firmware ELF", file=sys.stderr)
        raise SystemExit(1)
    statics[entry.name] = stack_report.static_worst(str(elfs[0]), entry)["total"]
out.write_text(json.dumps(statics, indent=2) + "\n", encoding="utf-8")
EOF

command -v colcon >/dev/null 2>&1 || { echo "colcon not found: run it in a ROS container"; exit 1; }
: "${ROS_DISTRO:?ROS_DISTRO is not set: run it in a ROS container}"
if [ -z "${AMENT_PREFIX_PATH:-}" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
  # shellcheck source=/dev/null
  set +u
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
fi
export R2S_BUILD_DIR=$build

bash scripts/bridge-test.sh --build-only || exit 1
# shellcheck source=/dev/null
set +u
source "$build/bridge/install/setup.bash"
set -u

# Scenario 17 imports the example interface package's message, service and
# action classes, so the package builds here and joins the environment the
# scenarios run in.
custom_install="$build/r2s_examples-install"
colcon --log-base "$build/r2s_examples-log" build \
  --base-paths "$root/examples/r2s_examples" \
  --build-base "$build/r2s_examples-build" \
  --install-base "$custom_install" \
  --event-handlers console_direct+ || exit 1
# shellcheck source=/dev/null
set +u
source "$custom_install/setup.bash"
set -u

# The scenario files import the framework as a package; direct launch_test
# runs need the same directory on the import path.
export PYTHONPATH=$root/tests/e2e${PYTHONPATH:+:$PYTHONPATH}
# The helper assertions run before any scenario, so a broken helper fails
# fast instead of mid-handshake; the script directory is already on the
# import path when Python runs the file directly.
python3 tests/e2e/checks_test.py || exit 1
python3 tests/e2e/test_avr_support.py || exit 1

# One DDS domain per suite run, so parallel runs on the shared host never see
# each other's topics: every process below inherits the same domain.
export ROS_DOMAIN_ID=${R2S_E2E_DOMAIN_ID:?e2e-lease.sh provides it}
echo "== e2e isolation: ROS_DOMAIN_ID=$ROS_DOMAIN_ID ZENOH_ROUTER_PORT=$R2S_ZENOH_ROUTER_PORT"
[ -n "${R2S_E2E_AVR_SHARD:-}" ] && echo "== e2e-avr shard $R2S_E2E_AVR_SHARD"

boards=${R2S_E2E_BOARDS:-"uno mega"}
rmws=${R2S_RMWS:-rmw_fastrtps_cpp rmw_cyclonedds_cpp rmw_zenoh_cpp}

status=0
failures=""

matrix_done=0
for rmw in $rmws; do
  echo "== e2e-avr: $rmw"
  export RMW_IMPLEMENTATION=$rmw
  router=""
  if [ "$rmw" = rmw_zenoh_cpp ]; then
    router=$(find "/opt/ros/$ROS_DISTRO" -name rmw_zenohd -type f 2>/dev/null | head -n 1)
    [ -n "$router" ] || { echo "rmw_zenohd not found for $ROS_DISTRO"; status=1; break; }
    # A router per run on the leased port, and every node pointed at it, so
    # concurrent suites never share a Zenoh session the way the DDS domain
    # separates the other legs. Multicast scouting stays off, as in the
    # distro default: otherwise every leased router joins one multicast
    # group and the suites merge no matter the port.
    router_config=$build/zenoh-router-$R2S_ZENOH_ROUTER_PORT.json5
    session_config=$build/zenoh-session-$R2S_ZENOH_ROUTER_PORT.json5
    printf '{\n  mode: "router",\n  scouting: { multicast: { enabled: false } },\n  listen: {\n    endpoints: ["tcp/127.0.0.1:%s"],\n  },\n}\n' "$R2S_ZENOH_ROUTER_PORT" >"$router_config"
    printf '{\n  scouting: { multicast: { enabled: false } },\n  connect: {\n    endpoints: ["tcp/127.0.0.1:%s"],\n  },\n}\n' "$R2S_ZENOH_ROUTER_PORT" >"$session_config"
    export ZENOH_ROUTER_CONFIG_URI=$router_config
    export ZENOH_SESSION_CONFIG_URI=$session_config
    "$router" >/dev/null 2>&1 &
    router=$!
    sleep 2
    kill -0 "$router" 2>/dev/null || { echo "rmw_zenohd on port $R2S_ZENOH_ROUTER_PORT died"; status=1; break; }
  fi
  for board in $boards; do
    export R2S_E2E_BOARD=$board
    for scenario in 1 2 3 4 12 14 16 17 18 19; do
      r2s_avr_in_shard "test_scenario_${scenario}_avr" || continue
      # Same R2S_E2E_SKIP contract as run.sh, matched on the avr file name.
      case " ${R2S_E2E_SKIP:-} " in
        *" test_scenario_${scenario}_avr "*) echo "skip test_scenario_${scenario}_avr (R2S_E2E_SKIP)" ;;
        *)
          scenario_log=$build/scenario-logs/${board}.${rmw}.test_scenario_${scenario}_avr.log
          # A first-attempt failure reruns the scenario once inside the
          # helper; a recovery warns and lands in the flakes record, so a
          # second failure still reads as a regression.
          if r2s_rerun_scenario "test_scenario_${scenario}_avr board=$board rmw=$rmw" "$scenario_log" "$flakes_log" timeout 300 launch_test "tests/e2e/test_scenario_${scenario}_avr.py"; then
            code=0
          else
            code=$?
            status=1
            # One line per failed scenario file, so a nonzero exit always
            # names its cause even when the failure scrolled out of the tail.
            # A launch whose node died reports no FAIL line, so the report
            # also prints the launch-layer naming lines and the failed
            # scenario tail from its own log.
            line="e2e-failure: test_scenario_${scenario}_avr board=$board rmw=$rmw exit=$code"
            [ "$code" -eq 124 ] && line="$line (timeout)"
            echo "$line"
            grep -E "^(FAIL|ERROR): |Processes under test stopped before tests completed|Process '.+' exited with [0-9]+" "$scenario_log" | head -20
            echo "--- test_scenario_${scenario}_avr tail (board=$board rmw=$rmw) ---"
            tail -30 "$scenario_log"
            failures="$failures$line
"
          fi
          ;;
      esac
    done
  done
  # The baud matrix runs once, under the first RMW of the loop: one
  # representative flow per baud per board keeps the e2e-avr job small.
  if [ "$matrix_done" = 0 ]; then
    matrix_done=1
    for board in $boards; do
      export R2S_E2E_BOARD=$board
      for baud in $bauds; do
        export R2S_E2E_BAUD=$baud
        r2s_avr_in_shard test_baud_matrix_avr || continue
        case " ${R2S_E2E_SKIP:-} " in
          *" test_baud_matrix_avr "*) echo "skip test_baud_matrix_avr (R2S_E2E_SKIP)" ;;
          *)
            scenario_log=$build/scenario-logs/${board}.${rmw}.test_baud_matrix_avr@${baud}.log
            # Same rerun contract as the scenario loop: one more chance,
            # then the row reads as a regression.
            if r2s_rerun_scenario "test_baud_matrix_avr board=$board baud=$baud rmw=$rmw" "$scenario_log" "$flakes_log" timeout 300 launch_test "tests/e2e/test_baud_matrix_avr.py"; then
              code=0
            else
              code=$?
              status=1
              # Same per-failure line as the scenario loop, plus the baud:
              # one matrix row per baud per board shares the file name.
              # A launch whose node died reports no FAIL line, so the report
              # also prints the launch-layer naming lines and the row tail
              # from its own log.
              line="e2e-failure: test_baud_matrix_avr board=$board baud=$baud rmw=$rmw exit=$code"
              [ "$code" -eq 124 ] && line="$line (timeout)"
              echo "$line"
              grep -E "^(FAIL|ERROR): |Processes under test stopped before tests completed|Process '.+' exited with [0-9]+" "$scenario_log" | head -20
              echo "--- test_baud_matrix_avr tail (board=$board baud=$baud rmw=$rmw) ---"
              tail -30 "$scenario_log"
              failures="$failures$line
"
            fi
            ;;
        esac
      done
    done
  fi
  if [ -n "$router" ]; then kill "$router" 2>/dev/null || true; wait "$router" 2>/dev/null || true; fi
done

# Scenarios 6, 7, 9 and 10 carry the reconnect, reset, log and
# fault-injection coverage onto simavr (#847): the first board under the
# first RMW only, so the added wall clock stays a few minutes and the
# e2e-avr job keeps its budget (#742). Like the baud matrix, this is one
# representative leg per scenario, not the full board and RMW product.
first_rmw=${rmws%% *}
export RMW_IMPLEMENTATION=$first_rmw
router=""
if [ "$first_rmw" = rmw_zenoh_cpp ]; then
  router=$(find "/opt/ros/$ROS_DISTRO" -name rmw_zenohd -type f 2>/dev/null | head -n 1)
  [ -n "$router" ] || { echo "rmw_zenohd not found for $ROS_DISTRO"; status=1; }
  if [ -n "$router" ]; then
    router_config=$build/zenoh-router-$R2S_ZENOH_ROUTER_PORT.json5
    session_config=$build/zenoh-session-$R2S_ZENOH_ROUTER_PORT.json5
    printf '{\n  mode: "router",\n  scouting: { multicast: { enabled: false } },\n  listen: {\n    endpoints: ["tcp/127.0.0.1:%s"],\n  },\n}\n' "$R2S_ZENOH_ROUTER_PORT" >"$router_config"
    printf '{\n  scouting: { multicast: { enabled: false } },\n  connect: {\n    endpoints: ["tcp/127.0.0.1:%s"],\n  },\n}\n' "$R2S_ZENOH_ROUTER_PORT" >"$session_config"
    export ZENOH_ROUTER_CONFIG_URI=$router_config
    export ZENOH_SESSION_CONFIG_URI=$session_config
    "$router" >/dev/null 2>&1 &
    router=$!
    sleep 2
    kill -0 "$router" 2>/dev/null || { echo "rmw_zenohd on port $R2S_ZENOH_ROUTER_PORT died"; status=1; router=""; }
  fi
fi
export R2S_E2E_BOARD=${boards%% *}
for scenario in 6 7 9 10; do
    r2s_avr_in_shard "test_scenario_${scenario}_avr" || continue
    # Same R2S_E2E_SKIP contract as the main loop, matched on the avr file name.
    case " ${R2S_E2E_SKIP:-} " in
      *" test_scenario_${scenario}_avr "*) echo "skip test_scenario_${scenario}_avr (R2S_E2E_SKIP)" ;;
      *)
        scenario_log=$build/scenario-logs/${R2S_E2E_BOARD}.${first_rmw}.test_scenario_${scenario}_avr.log
        # A first-attempt failure reruns the scenario once inside the
        # helper; a recovery warns and lands in the flakes record, so a
        # second failure still reads as a regression.
        if r2s_rerun_scenario "test_scenario_${scenario}_avr board=$R2S_E2E_BOARD rmw=$first_rmw" "$scenario_log" "$flakes_log" timeout 300 launch_test "tests/e2e/test_scenario_${scenario}_avr.py"; then
          code=0
        else
          code=$?
          status=1
          # One line per failed scenario file, so a nonzero exit always
          # names its cause even when the failure scrolled out of the tail.
          line="e2e-failure: test_scenario_${scenario}_avr board=$R2S_E2E_BOARD rmw=$first_rmw exit=$code"
          [ "$code" -eq 124 ] && line="$line (timeout)"
          echo "$line"
          grep -E "^(FAIL|ERROR): |Processes under test stopped before tests completed|Process '.+' exited with [0-9]+" "$scenario_log" | head -20
          echo "--- test_scenario_${scenario}_avr tail (board=$R2S_E2E_BOARD rmw=$first_rmw) ---"
          tail -30 "$scenario_log"
          failures="$failures$line
"
        fi
        ;;
    esac
  done
if [ -n "$router" ]; then kill "$router" 2>/dev/null || true; wait "$router" 2>/dev/null || true; fi

# The hardware check runs here beside the scenarios: its emulated case drives
# the tool a person runs on a board, and the harness and the bridge install it
# needs are built above. It stays out of the RMW and board loops, since it
# launches its own bridge and firmware on one pty. The loop leaves the last
# RMW exported and, for zenoh, a connect config pointing at the router it just
# killed, so both are cleared first: the check's two nodes must discover each
# other on the distro default.
unset RMW_IMPLEMENTATION ZENOH_ROUTER_CONFIG_URI ZENOH_SESSION_CONFIG_URI
r2s_avr_in_shard test_hardware_check_avr &&
case " ${R2S_E2E_SKIP:-} " in
  *" test_hardware_check_avr "*)
    echo "skip test_hardware_check_avr (R2S_E2E_SKIP)"
    ;;
  *)
    check_log=$build/scenario-logs/test_hardware_check_avr.log
    if r2s_rerun_scenario "test_hardware_check_avr" "$check_log" "$flakes_log" timeout 600 python3 -m pytest tests/e2e/test_hardware_check_avr.py -q; then
      code=0
    else
      code=$?
      status=1
      line="e2e-failure: test_hardware_check_avr exit=$code"
      [ "$code" -eq 124 ] && line="$line (timeout)"
      echo "$line"
      failures="$failures$line
"
    fi
    ;;
esac

# A final list of every failure, so the report names each one whatever
# the output length.
if [ -n "$failures" ]; then
  echo "== e2e failures:"
  printf '%s' "$failures"
fi
# Every recovered flake, so a green run still shows what the rerun hid.
if [ -s "$flakes_log" ]; then
  echo "== e2e flakes (recovered by one rerun each):"
  cat "$flakes_log"
fi

# The report-only stack table: painted peaks next to the static figures.
# Never judged, so firmware without a measurement (a skipped scenario)
# warns here and reads n/a instead of failing the run.
PYTHONPATH="$root/tools" python3 - "$build/static-stack.json" "$R2S_E2E_AVR_STACK_OUT" \
  "$build/stack-paint-table.md" <<'EOF'
import json
import sys
from pathlib import Path

import stack_report

statics = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
try:
    measured = json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))
except (OSError, ValueError):
    measured = {}
if not isinstance(measured, dict):
    measured = {}
for name in sorted(statics):
    if name not in measured:
        print(f"run-avr: no measured stack for {name}", file=sys.stderr)
Path(sys.argv[3]).write_text(stack_report.measured_table(statics, measured), encoding="utf-8")
EOF
table_status=$?
if [ "$table_status" -ne 0 ]; then
  echo "run-avr: the stack table failed" >&2
  status=1
else
  echo "== stack paint vs static"
  cat "$build/stack-paint-table.md"
  if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
    {
      echo "### Stack paint vs static"
      echo
      cat "$build/stack-paint-table.md"
    } >>"$GITHUB_STEP_SUMMARY"
  fi
fi
exit $status

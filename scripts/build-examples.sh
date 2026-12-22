#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build one example per generate layout: the cmake firmware for the ATmega328P
# and the Arduino sketch for Uno and Mega. The layout outputs are checked in
# under examples/ and pinned by the generator tests; this script only
# assembles and compiles, so a contributor and CI share it. Builds go under
# R2S_BUILD_DIR, so the tree stays clean.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/examples
# One lock for the examples build directory, held for the whole run: a direct
# run and a suite run of one tree must not write the same ELF at once.
if [ -z "${R2S_EXAMPLES_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_EXAMPLES_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build/.lock" \
    bash "$root/scripts/build-examples.sh" "$@"
fi
mkdir -p "$build" || exit 1

# A known-broken sketch skips by name with its ticket (#785): the registry
# check fails the run on wiring, so a typo never silences a build.
. "$root/scripts/build-examples-skip.sh"
check_examples_gaps || exit 1

# The RAM the runtime path costs, printed from the linked ELF: the topic
# table the core announces, the records beside it, and the marginal cost of
# one topic. The table is sized for the worst case, so the per-topic figure
# divides the table by its capacity, not by the topics the sketch registered.
# The subscriber's message storage is no runtime symbol: it lives in the
# sketch's own Subscription object, so its size is printed too.
report_runtime_ram() {
  local elf=$1 board=$2 sketch=$3 flags=$4
  local table publishers subscribers capacity per_topic
  local battery_pub cmd_vel_sub registered

  table=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "r2s_runtime_topics" { print $2; exit }')
  publishers=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "r2s_runtime_publishers" { print $2; exit }')
  subscribers=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "r2s_runtime_subscribers" { print $2; exit }')
  if [ -z "$table" ]; then
    echo "arduino_minimal ($board): the firmware links no runtime topic table" >&2
    return 1
  fi
  # avr-nm prints the sizes in hex, so they are read as hex numbers.
  table=$((16#${table}))
  publishers=$((16#${publishers:-0}))
  subscribers=$((16#${subscribers:-0}))
  # The table is sized for the build's topic limit, which the flags raise
  # and the core's header defaults.
  capacity=$(printf '%s\n' "$flags" | awk '{ for (i = 1; i < NF; i++) if ($i ~ /R2S_TOPIC_MAX_COUNT=/) print $i }' |
    cut -d= -f2)
  if [ -z "$capacity" ]; then
    capacity=$(awk '/^#define R2S_TOPIC_MAX_COUNT/ { print $3 }' "$root/core/include/r2s/r2s_topics.h" | tr -d 'u')
  fi
  per_topic=0
  if [ -n "$capacity" ] && [ "$capacity" -gt 0 ]; then
    per_topic=$((table / capacity))
  fi
  battery_pub=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "battery_pub" { print $2; exit }')
  cmd_vel_sub=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "cmd_vel_sub" { print $2; exit }')
  battery_pub=$((16#${battery_pub:-0}))
  cmd_vel_sub=$((16#${cmd_vel_sub:-0}))
  registered=$(grep -c 'r2s::\(Publisher\|Subscription\)<' "$sketch")
  echo "arduino_minimal ($board): runtime RAM"
  echo "  topic table: $table bytes for $capacity topics ($per_topic bytes per topic)"
  echo "  publisher records: $publishers bytes"
  echo "  subscriber records: $subscribers bytes"
  echo "  sketch objects: battery_pub $battery_pub bytes, cmd_vel_sub $cmd_vel_sub bytes"
  echo "  topics the sketch registers: $registered"
}

# The RAM the action path costs, printed from the linked ELF: the action
# table the core announces, the records beside it, and the marginal cost
# of one action. The table is sized for the worst case, so the per-action
# figure divides the table by its capacity, not by the actions the sketch
# registered. The server's goal storage lives in the sketch's own Server
# object, so its size is printed too.
report_action_ram() {
  local elf=$1 board=$2 sketch=$3 flags=$4
  local table servers capacity per_action
  local fib registered

  table=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "r2s_action_table" { print $2; exit }')
  servers=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "r2s_action_servers" { print $2; exit }')
  if [ -z "$table" ]; then
    echo "arduino_action ($board): the firmware links no action table" >&2
    return 1
  fi
  # avr-nm prints the sizes in hex, so they are read as hex numbers.
  table=$((16#${table}))
  servers=$((16#${servers:-0}))
  capacity=$(printf '%s\n' "$flags" | awk '{ for (i = 1; i < NF; i++) if ($i ~ /R2S_ACTION_MAX_COUNT=/) print $i }' |
    cut -d= -f2)
  if [ -z "$capacity" ]; then
    capacity=$(awk '/^#define R2S_ACTION_MAX_COUNT/ { print $3 }' "$root/core/include/r2s/r2s_actions.h" | tr -d 'u')
  fi
  per_action=0
  if [ -n "$capacity" ] && [ "$capacity" -gt 0 ]; then
    per_action=$((table / capacity))
  fi
  fib=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "fib" { print $2; exit }')
  fib=$((16#${fib:-0}))
  registered=$(grep -c 'r2s::action::Server<' "$sketch")
  echo "arduino_action ($board): action RAM"
  echo "  action table: $table bytes for $capacity actions ($per_action bytes per action)"
  echo "  server records: $servers bytes"
  echo "  sketch objects: fib $fib bytes"
  echo "  actions the sketch registers: $registered"
}

# The RAM the service path costs, printed from the linked ELF: the service
# table the core announces, the records beside it, and the marginal cost
# of one service. The table is sized for the worst case, so the per-service
# figure divides the table by its capacity, not by the services the sketch
# registered. The server's answer buffer lives in the sketch's own Server
# object, so its size is printed too.
report_service_ram() {
  local elf=$1 board=$2 sketch=$3 flags=$4
  local table servers capacity per_service
  local reset_srv trigger_cli registered

  table=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "r2s_service_table" { print $2; exit }')
  servers=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "r2s_service_servers" { print $2; exit }')
  if [ -z "$table" ]; then
    echo "arduino_service ($board): the firmware links no service table" >&2
    return 1
  fi
  # avr-nm prints the sizes in hex, so they are read as hex numbers.
  table=$((16#${table}))
  servers=$((16#${servers:-0}))
  capacity=$(printf '%s\n' "$flags" | awk '{ for (i = 1; i < NF; i++) if ($i ~ /R2S_SERVICE_MAX_COUNT=/) print $i }' |
    cut -d= -f2)
  if [ -z "$capacity" ]; then
    capacity=$(awk '/^#define R2S_SERVICE_MAX_COUNT/ { print $3 }' "$root/core/include/r2s/r2s_services.h" | tr -d 'u')
  fi
  per_service=0
  if [ -n "$capacity" ] && [ "$capacity" -gt 0 ]; then
    per_service=$((table / capacity))
  fi
  reset_srv=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "reset_srv" { print $2; exit }')
  trigger_cli=$(avr-nm --print-size "$elf" 2>/dev/null | awk '$4 == "trigger_cli" { print $2; exit }')
  reset_srv=$((16#${reset_srv:-0}))
  trigger_cli=$((16#${trigger_cli:-0}))
  registered=$(grep -c -e 'r2s::Service<' -e 'r2s::Client<' "$sketch")
  echo "arduino_service ($board): service RAM"
  echo "  service table: $table bytes for $capacity services ($per_service bytes per service)"
  echo "  server records: $servers bytes"
  echo "  sketch objects: reset_srv $reset_srv bytes, trigger_cli $trigger_cli bytes"
  echo "  services the sketch registers: $registered"
}

status=0
for sketch in examples/arduino_minimal/arduino_minimal.ino examples/arduino_xmacro/arduino_xmacro.ino \
  examples/arduino_hello/arduino_hello.ino examples/arduino_blink/arduino_blink.ino \
  examples/arduino_button/arduino_button.ino examples/arduino_servo/arduino_servo.ino \
  examples/arduino_range/arduino_range.ino examples/arduino_service/arduino_service.ino; do
  # The port glue lives in the library now: a sketch defining a port function
  # or opening its own linkage block would shadow or split it, so it fails.
  # Calls and comments still name the port API, so only a definition counts:
  # the five port functions with their contract return types.
  if grep -n -e '^\(uint16_t \|void \|uint32_t \)r2s_port_' -e 'extern "C" {' "$sketch"; then
    echo "$sketch: the sketch must not define port functions or linkage blocks" >&2
    status=1
  fi
done
# Whether the ELF's symbol table names a symbol: reads the whole table
# first, since grep -q quits on its first match and the closed pipe fails
# the producer under pipefail. Defined before the first firmware build,
# since the ring gates below already ask it.
elf_has_symbol() {
    local elf=$1
    local want=$2
    local symbols

    symbols=$(avr-nm "$elf" 2>/dev/null || true)
    case $symbols in
        *"$want"*) return 0 ;;
        *) return 1 ;;
    esac
}
if ! skip_example cmake_minimal; then
  cmake -S examples/cmake_minimal -B "$build/cmake_minimal" \
    --toolchain "$root/examples/cmake_minimal/avr-toolchain.cmake" \
    -DR2S_WERROR=ON -DCMAKE_C_FLAGS="-fstack-usage" || status=1
  cmake --build "$build/cmake_minimal" || status=1
  if [ "$status" -eq 0 ]; then
    avr-size "$build/cmake_minimal/hello_cmake" || status=1
    # The receive path runs through the RX-complete interrupt into the core
    # ring: without R2S_WITH_RX_RING the core compiles no r2s_rx_push.
    if ! elf_has_symbol "$build/cmake_minimal/hello_cmake" r2s_rx_push; then
      echo "cmake_minimal: the firmware links no receive ring (want R2S_WITH_RX_RING)" >&2
      status=1
    fi
  fi
fi

# The custom-interface example: r2s-gen emits its pair from the example
# interface package beside it, so the walkthrough's custom message, service
# and action compile against the generated static API on the board toolchain.
# The generated pair is emitted into the build tree, never checked in, and
# the firmware target sits outside any `build/` directory so the budget
# scanners find it.
if ! skip_example r2s_examples; then
  custom_gen="$build/r2s_examples-gen"
  PYTHONPATH="$root/gen" python3 -m r2s_gen.cli generate \
    --config "$root/examples/r2s_examples/custom_firmware/r2s.yaml" \
    --msg-path "$root/examples" --out "$custom_gen" --layout cmake || status=1
  cmake -S examples/r2s_examples/custom_firmware -B "$build/r2s_examples" \
    --toolchain "$root/examples/r2s_examples/custom_firmware/avr-toolchain.cmake" \
    -DR2S_GENERATED_DIR="$custom_gen" -DR2S_WERROR=ON -DCMAKE_C_FLAGS="-fstack-usage" || status=1
  cmake --build "$build/r2s_examples" || status=1
  if [ "$status" -eq 0 ]; then
    avr-size "$build/r2s_examples/custom_firmware.elf" || status=1
    # The receive path runs through the RX-complete interrupt into the core
    # ring: without R2S_WITH_RX_RING the core compiles no r2s_rx_push.
    if ! elf_has_symbol "$build/r2s_examples/custom_firmware.elf" r2s_rx_push; then
      echo "custom_firmware: the firmware links no receive ring (want R2S_WITH_RX_RING)" >&2
      status=1
    fi
  fi
fi

# The runtime sketch builds against the bundled library: r2s-gen emits the
# library at build time, the core and the C++ runtime layer join it here,
# and no r2s.yaml is involved. The sketch registers its topics while it
# runs, so the library carries the runtime API and the message headers
# instead of a generated topic table.
stage="$build/arduino_minimal"
rm -rf "$stage"
mkdir -p "$stage/src/r2s" || status=1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$stage" || exit 1
cp core/include/r2s/*.h "$stage/src/r2s/" || status=1
cp core/src/*.c "$stage/src/" || status=1
rm -f "$stage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$stage/src/" || status=1
cp cpp/include/r2s/runtime.hpp cpp/include/r2s/dispatch.hpp cpp/include/r2s/registry.hpp \
  "$stage/src/r2s/" || status=1
cp cpp/src/runtime.cpp "$stage/src/" || status=1
# The action registry joins the runtime library: without the actions flag
# the source stays an empty translation unit, so the task sketches link
# the same stage unchanged.
cp cpp/include/r2s/action.hpp "$stage/src/r2s/" || status=1
cp cpp/src/action.cpp "$stage/src/" || status=1
# The service registry joins the runtime library the same way: without the
# services flag the source stays an empty translation unit.
cp cpp/include/r2s/service.hpp "$stage/src/r2s/" || status=1
cp cpp/src/service.cpp "$stage/src/" || status=1
# The core never includes the generated header, so the limits travel as -D
# flags read from it: the same set the cmake layout passes as definitions.
# A library cannot set its own flags on this toolchain, hence --build-property.
extras=$(PYTHONPATH="$root/gen" python3 - "$stage/src/r2s_bundled.h" <<'EOF'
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
# A flag string without the limits would compile a firmware that silently
# ignores every subscription or refuses its own table, so every value must
# be present and non-empty.
case "$extras" in
    *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
    *)
        echo "build-examples: the extracted flags name no limits ($extras)" >&2
        exit 1
        ;;
esac
# The symbol helper lives before the first firmware build above.
if ! skip_example arduino_minimal; then
  for board in uno mega; do
    out="$build/arduino_minimal/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --build-property "compiler.c.extra_flags=$extras -fstack-usage" \
      --build-property "compiler.cpp.extra_flags=$extras -fstack-usage" \
      --library "$stage" --build-path "$out/build" --output-dir "$out" examples/arduino_minimal || status=1
    # The subscriber records prove the codec flag reached the core. The
    # runtime path has no generated receive buffer like the static one, but
    # the records are only reachable through the dispatch hook, and the
    # linker drops them when the core never dispatches a user frame.
    if ! elf_has_symbol "$out/arduino_minimal.ino.elf" r2s_runtime_subscribers; then
      echo "arduino_minimal ($board): the firmware links no subscriber records" >&2
      status=1
    fi
    report_runtime_ram "$out/arduino_minimal.ino.elf" "$board" examples/arduino_minimal/arduino_minimal.ino "$extras"
  done
fi

# The action sketch builds against the same runtime library with the
# actions channel on: the bundled flags leave the channel out, so its
# compile adds the flag. Its Float32-only exchange fits small frames, so
# it also caps the frame at 128: the channel shares one scratch buffer,
# and the bundle's 325-byte frames fail the AVR frame guard.
aextras="$extras -DR2S_WITH_ACTIONS -DR2S_MAX_FRAME=128"
if ! skip_example arduino_action; then
  for board in uno mega; do
    out="$build/arduino_action/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --build-property "compiler.c.extra_flags=$aextras -fstack-usage" \
      --build-property "compiler.cpp.extra_flags=$aextras -fstack-usage" \
      --library "$stage" --build-path "$out/build" --output-dir "$out" examples/arduino_action || status=1
    if ! elf_has_symbol "$out/arduino_action.ino.elf" r2s_action_table; then
      echo "arduino_action ($board): the firmware links no action table" >&2
      status=1
    fi
    report_action_ram "$out/arduino_action.ino.elf" "$board" examples/arduino_action/arduino_action.ino \
      "$aextras" || status=1
  done
fi

# The service sketch builds against the same runtime library with the
# services channel on: the bundled flags leave the channel out, so its
# compile adds the flag. Its Trigger-only exchange fits small frames, so
# it caps the frame at 64: the service channel shares one scratch buffer
# between its servers and the pump, while the blocking call keeps its own
# stack buffer across a nested pump. A bigger frame fails the AVR frame
# guard instead of crashing the Uno on its first QUERY.
svex="$extras -DR2S_WITH_SERVICES -DR2S_MAX_FRAME=64"
if ! skip_example arduino_service; then
  for board in uno mega; do
    out="$build/arduino_service/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --build-property "compiler.c.extra_flags=$svex -fstack-usage" \
      --build-property "compiler.cpp.extra_flags=$svex -fstack-usage" \
      --library "$stage" --build-path "$out/build" --output-dir "$out" examples/arduino_service || status=1
    if ! elf_has_symbol "$out/arduino_service.ino.elf" r2s_service_table; then
      echo "arduino_service ($board): the firmware links no service table" >&2
      status=1
    fi
    report_service_ram "$out/arduino_service.ino.elf" "$board" examples/arduino_service/arduino_service.ino \
      "$svex" || status=1
  done
fi

# The IDE route: the installed library configures the build itself, with no
# build property. A copy of the stage enables each sized channel the way an
# IDE sketch would, by uncommenting its config line and setting its frame,
# and the channel sketch compiles against that copy with no extra flags. The
# firmware lands in a scratch directory outside the measured build tree, so
# the size and stack scanners never see it.
ide_scratch=$(mktemp -d "${TMPDIR:-/tmp}/r2s-examples-ide.XXXXXX") || status=1
ide_channel_stage() {
  local channel=$1 frame=$2
  local dest="$ide_scratch/ide_$channel"
  rm -rf "$dest"
  cp -R "$stage" "$dest" || return 1
  sed -i -e "s|^/\* #define $channel \*/$|#define $channel|" \
    -e "s/^#define R2S_MAX_FRAME [0-9]*u$/#define R2S_MAX_FRAME ${frame}u/" \
    "$dest/src/r2s_config.h" || return 1
}
if ! skip_example arduino_service; then
  ide_channel_stage R2S_WITH_SERVICES 64 || status=1
  for board in uno mega; do
    out="$ide_scratch/arduino_service/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --library "$ide_scratch/ide_R2S_WITH_SERVICES" --build-path "$out/build" --output-dir "$out" \
      examples/arduino_service || status=1
    if ! elf_has_symbol "$out/arduino_service.ino.elf" r2s_service_table; then
      echo "arduino_service ($board): the IDE route links no service table" >&2
      status=1
    fi
  done
fi
if ! skip_example arduino_action; then
  ide_channel_stage R2S_WITH_ACTIONS 128 || status=1
  for board in uno mega; do
    out="$ide_scratch/arduino_action/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --library "$ide_scratch/ide_R2S_WITH_ACTIONS" --build-path "$out/build" --output-dir "$out" \
      examples/arduino_action || status=1
    if ! elf_has_symbol "$out/arduino_action.ino.elf" r2s_action_table; then
      echo "arduino_action ($board): the IDE route links no action table" >&2
      status=1
    fi
  done
fi
# The time channel keeps no frame-sized buffers, so the frame stays at the
# bundle default. The range sketch fills its stamp only with the channel on,
# so the build itself proves the IDE route enables it: without the
# uncommented line the stamp call would not compile.
if ! skip_example arduino_range; then
  ide_channel_stage R2S_WITH_TIME 325 || status=1
  for board in uno mega; do
    out="$ide_scratch/arduino_range/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --library "$ide_scratch/ide_R2S_WITH_TIME" --build-path "$out/build" --output-dir "$out" \
      examples/arduino_range || status=1
  done
fi
rm -rf "$ide_scratch"

# The task sketches build against the same runtime library: they register
# their topics while they run, so the staged bundle above serves them all
# with no new stage. Each firmware links the runtime topic table, which a
# static sketch would not.
for sketch in arduino_hello arduino_blink arduino_button arduino_button_led arduino_servo arduino_range arduino_tutorial; do
  skip_example "$sketch" && continue
  for board in uno mega; do
    out="$build/$sketch/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" \
      --build-property "compiler.c.extra_flags=$extras -fstack-usage" \
      --build-property "compiler.cpp.extra_flags=$extras -fstack-usage" \
      --library "$stage" --build-path "$out/build" --output-dir "$out" "examples/$sketch" || status=1
    if ! elf_has_symbol "$out/$sketch.ino.elf" r2s_runtime_topics; then
      echo "$sketch ($board): the firmware links no runtime topic table" >&2
      status=1
    fi
  done
done

# The X-macro sketch builds against the bundled library: r2s-gen emits the
# library at build time, the core joins it like above, and no r2s.yaml is
# involved. The sketch uses two publishers and two subscribers, so the
# Imu and Quaternion tables must be absent from the firmware: the linker
# drops the bundled tables no topic names.
xstage="$build/arduino_xmacro"
rm -rf "$xstage"
mkdir -p "$xstage/src/r2s" || status=1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$xstage" || exit 1
cp core/include/r2s/*.h "$xstage/src/r2s/" || status=1
cp core/src/*.c "$xstage/src/" || status=1
rm -f "$xstage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$xstage/src/" || status=1
xextras=$(PYTHONPATH="$root/gen" python3 - "$xstage/src/r2s_bundled.h" <<'EOF'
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
case "$xextras" in
    *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
    *)
        echo "build-examples: the extracted bundle flags name no limits ($xextras)" >&2
        exit 1
        ;;
esac
if ! skip_example arduino_xmacro; then
  for board in uno mega; do
    out="$build/arduino_xmacro/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" --build-property "compiler.c.extra_flags=$xextras -fstack-usage" \
      --build-property "compiler.cpp.extra_flags=$xextras -fstack-usage" \
      --library "$xstage" --build-path "$out/build" --output-dir "$out" examples/arduino_xmacro || status=1
    if ! elf_has_symbol "$out/arduino_xmacro.ino.elf" r2s_rx_buf; then
      echo "arduino_xmacro ($board): the firmware links no receive buffer" >&2
      status=1
    fi
    for unused in sensor_msgs_Imu geometry_msgs_Quaternion std_msgs_Header; do
      if elf_has_symbol "$out/arduino_xmacro.ino.elf" "r2s_bundled_table_$unused"; then
        echo "arduino_xmacro ($board): the linker kept the unused $unused table" >&2
        status=1
      fi
    done
  done
fi

# The static C++ sketch builds against the same bundled library: the rows
# expand to the global objects through the static header, so one publisher
# and one subscription link the receive buffer while the runtime registry
# stays out: a static firmware links no runtime topic table.
sstage="$build/arduino_static"
rm -rf "$sstage"
mkdir -p "$sstage/src/r2s" || status=1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$sstage" || exit 1
cp core/include/r2s/*.h "$sstage/src/r2s/" || status=1
cp core/src/*.c "$sstage/src/" || status=1
rm -f "$sstage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$sstage/src/" || status=1
sextras=$(PYTHONPATH="$root/gen" python3 - "$sstage/src/r2s_bundled.h" <<'EOF'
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
case "$sextras" in
    *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
    *)
        echo "build-examples: the extracted bundle flags name no limits ($sextras)" >&2
        exit 1
        ;;
esac
if ! skip_example arduino_static; then
  for board in uno mega; do
    out="$build/arduino_static/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" --build-property "compiler.c.extra_flags=$sextras" \
      --build-property "compiler.cpp.extra_flags=$sextras" \
      --library "$sstage" --build-path "$out/build" --output-dir "$out" examples/arduino_static || status=1
    if ! elf_has_symbol "$out/arduino_static.ino.elf" r2s_rx_buf; then
      echo "arduino_static ($board): the firmware links no receive buffer" >&2
      status=1
    fi
    if elf_has_symbol "$out/arduino_static.ino.elf" r2s_runtime_topics; then
      echo "arduino_static ($board): the firmware links the runtime topic table" >&2
      status=1
    fi
    for unused in sensor_msgs_Imu geometry_msgs_Quaternion std_msgs_Header; do
      if elf_has_symbol "$out/arduino_static.ino.elf" "r2s_bundled_table_$unused"; then
        echo "arduino_static ($board): the linker kept the unused $unused table" >&2
        status=1
      fi
    done
  done
fi
# The C X-macro sketch builds against the same bundled library: its rows
# spell the generated C struct names, so a pure-C translation unit expands
# the table, the publish functions and the dispatch, with the same receive
# buffer checks as the C++ lists and no runtime topic table.
cstage="$build/arduino_xmacro_c"
rm -rf "$cstage"
mkdir -p "$cstage/src/r2s" || status=1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli bundle --distro jazzy --out "$cstage" || exit 1
cp core/include/r2s/*.h "$cstage/src/r2s/" || status=1
cp core/src/*.c "$cstage/src/" || status=1
rm -f "$cstage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$cstage/src/" || status=1
cextras=$(PYTHONPATH="$root/gen" python3 - "$cstage/src/r2s_bundled.h" <<'EOF'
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
case "$cextras" in
    *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
    *)
        echo "build-examples: the extracted bundle flags name no limits ($cextras)" >&2
        exit 1
        ;;
esac
if ! skip_example arduino_xmacro_c; then
  for board in uno mega; do
    out="$build/arduino_xmacro_c/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" --build-property "compiler.c.extra_flags=$cextras" \
      --library "$cstage" --build-path "$out/build" --output-dir "$out" examples/arduino_xmacro_c || status=1
    if ! elf_has_symbol "$out/arduino_xmacro_c.ino.elf" r2s_rx_buf; then
      echo "arduino_xmacro_c ($board): the firmware links no receive buffer" >&2
      status=1
    fi
    if elf_has_symbol "$out/arduino_xmacro_c.ino.elf" r2s_runtime_topics; then
      echo "arduino_xmacro_c ($board): the firmware links the runtime topic table" >&2
      status=1
    fi
    for unused in sensor_msgs_Imu geometry_msgs_Quaternion std_msgs_Header; do
      if elf_has_symbol "$out/arduino_xmacro_c.ino.elf" "r2s_bundled_table_$unused"; then
        echo "arduino_xmacro_c ($board): the linker kept the unused $unused table" >&2
        status=1
      fi
    done
  done
fi

# The custom-type X-macro sketch builds against a library for the example's
# own message: `r2s-gen types` emits it from the interface package beside the
# example, so the row names a custom type exactly as a bundled one is named.
# The library replaces the bundled stage, so the firmware must link the
# package's table and no bundled one.
custstage="$build/arduino_xmacro_custom"
rm -rf "$custstage"
mkdir -p "$custstage/src/r2s" || status=1
PYTHONPATH="$root/gen" python3 -m r2s_gen.cli types \
  r2s_examples/msg/SensorReading --msg-path "$root/examples" \
  --layout arduino --out "$custstage" || exit 1
cp core/include/r2s/*.h "$custstage/src/r2s/" || status=1
cp core/src/*.c "$custstage/src/" || status=1
rm -f "$custstage/src/test_reset.c"
cp ports/arduino/r2s_arduino_port.cpp ports/arduino/r2s_arduino_port.h "$custstage/src/" || status=1
custextras=$(PYTHONPATH="$root/gen" python3 - "$custstage/src/r2s_bundled.h" <<'EOF'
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
case "$custextras" in
    *R2S_WITH_CODEC*R2S_MAX_FRAME=[0-9]*R2S_MAX_NEST=[0-9]*) ;;
    *)
        echo "build-examples: the extracted custom flags name no limits ($custextras)" >&2
        exit 1
        ;;
esac
if ! skip_example arduino_xmacro_custom; then
  for board in uno mega; do
    out="$build/arduino_xmacro_custom/$board"
    arduino-cli compile --fqbn "arduino:avr:$board" --build-property "compiler.c.extra_flags=$custextras" \
      --build-property "compiler.cpp.extra_flags=$custextras" \
      --library "$custstage" --build-path "$out/build" --output-dir "$out" examples/arduino_xmacro_custom || status=1
    if ! elf_has_symbol "$out/arduino_xmacro_custom.ino.elf" r2s_bundled_entries_r2s_examples_msg_SensorReading; then
      echo "arduino_xmacro_custom ($board): the firmware links no descriptor for the custom type" >&2
      status=1
    fi
    if elf_has_symbol "$out/arduino_xmacro_custom.ino.elf" r2s_runtime_topics; then
      echo "arduino_xmacro_custom ($board): the firmware links the runtime topic table" >&2
      status=1
    fi
  done
fi

# The stack budgets need .su files, which avr-gcc does not write under the
# shipped link-time optimized flags, so the budget gate rebuilds each sketch
# without LTO under stack/. Same sources and defines, only the optimizer
# differs, and the deeper non-LTO paths overestimate rather than hide.
if [ -n "${R2S_STACK_BUILD:-}" ]; then
  for sketch in arduino_minimal arduino_action arduino_service arduino_hello arduino_blink arduino_button \
    arduino_button_led arduino_servo arduino_range arduino_tutorial arduino_xmacro arduino_static arduino_xmacro_c \
    arduino_xmacro_custom; do
    skip_example "$sketch" && continue
    # The runtime sketches share the minimal stage; the static C++ and C
    # sketches keep their own.
    case "$sketch" in
    arduino_action)
      sstage_lib=$stage
      sflags=$aextras
      ;;
    arduino_service)
      sstage_lib=$stage
      sflags=$svex
      ;;
    arduino_xmacro)
      sstage_lib=$xstage
      sflags=$xextras
      ;;
    arduino_xmacro_c)
      sstage_lib=$cstage
      sflags=$cextras
      ;;
    arduino_xmacro_custom)
      sstage_lib=$custstage
      sflags=$custextras
      ;;
    arduino_static)
      sstage_lib=$sstage
      sflags=$sextras
      ;;
    *)
      sstage_lib=$stage
      sflags=$extras
      ;;
    esac
    for board in uno mega; do
      sout="$build/stack/$sketch/$board"
      arduino-cli compile --fqbn "arduino:avr:$board" \
        --build-property "compiler.c.extra_flags=$sflags -fno-lto -fstack-usage" \
        --build-property "compiler.cpp.extra_flags=$sflags -fno-lto -fstack-usage" \
        --build-property "compiler.c.elf.extra_flags=-fno-lto" \
        --library "$sstage_lib" --build-path "$sout" "examples/$sketch" || status=1
    done
  done
fi
# The example timing tests drive each loop on the host against a scripted
# tick: resync for the examples, catch-up for the slice. The runtime timing
# tests pace each sketch against a scripted link. No DDS is involved.
bash "$root/examples/tests/run.sh" || status=1
python3 -m pytest "$root/examples/tests/test_button_led.py" -q || status=1
python3 -m pytest "$root/examples/tests/test_runtime_timing.py" -q || status=1

# Every Arduino example runs on an emulated Uno, so CI proves the link
# beyond the compile for each sketch, not just the ones that need no
# peripheral. The button sketch publishes only on a debounced edge, so its
# press test drives pin D2 through the harness pin toggle. Only the Uno
# image runs to keep the added time small; the Mega firmware still builds
# above.
# The budgets gate rebuilds everything with stack instrumentation, so it
# skips this behavior leg and judges sizes only. R2S_EXAMPLES_NO_SIMAVR does
# the same for the stubbed scope test, whose fake toolchain cannot produce
# runnable firmware; real runs always prove the link.
if [ -z "${R2S_STACK_BUILD:-}" ] && [ -z "${R2S_EXAMPLES_NO_SIMAVR:-}" ]; then
  # The harness builds in its own directory beside this one, so its firmware
  # never lands where the budget scanners walk; the renamed simavr inputs
  # stage outside both and are removed afterwards.
  bash "$root/tests/harness/simavr/run.sh" --build-only || status=1
  sim_harness=$(dirname "$build")/harness/simavr
  sim_fw=$(mktemp -d "${TMPDIR:-/tmp}/r2s-examples-simavr.XXXXXX") || status=1
  # A skipped sketch leaves no firmware: only the images that built prove
  # their link, selected per image so a gap for one never silences the
  # other. The node ids name each case, so a renamed test fails the run
  # instead of selecting nothing.
  sim_tests=()
  if ! skip_example arduino_hello; then
    cp "$build/arduino_hello/uno/arduino_hello.ino.elf" "$sim_fw/hello-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr.py::test_hello_announces_its_chatter_topic"
      "$root/examples/tests/test_examples_simavr.py::test_hello_publishes_strings_within_its_bound"
    )
  fi
  if ! skip_example arduino_blink; then
    cp "$build/arduino_blink/uno/arduino_blink.ino.elf" "$sim_fw/blink-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr.py::test_blink_answers_bool_without_an_error"
    )
  fi
  action_built=1
  if skip_example arduino_action; then
    action_built=0
  else
    cp "$build/arduino_action/uno/arduino_action.ino.elf" "$sim_fw/action-atmega328p.elf" || status=1
  fi
  # The runtime sketches announce and exchange over the runtime API: the
  # minimal pair publishes battery and takes cmd_vel, the button publishes
  # on a harness-driven press, button_led repeats its state and takes led,
  # the servo takes its angle, and the range publishes its reading. The
  # node ids name each case, so a renamed test fails the run instead of
  # selecting nothing.
  if ! skip_example arduino_minimal; then
    cp "$build/arduino_minimal/uno/arduino_minimal.ino.elf" "$sim_fw/minimal-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_runtime.py::test_minimal_announces_battery_and_cmd_vel"
      "$root/examples/tests/test_examples_simavr_runtime.py::test_minimal_publishes_battery_and_takes_twist"
    )
  fi
  if ! skip_example arduino_button; then
    cp "$build/arduino_button/uno/arduino_button.ino.elf" "$sim_fw/button-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_runtime.py::test_button_announces_its_button_topic"
      "$root/examples/tests/test_examples_simavr_runtime.py::test_button_publishes_on_press"
    )
  fi
  if ! skip_example arduino_button_led; then
    cp "$build/arduino_button_led/uno/arduino_button_led.ino.elf" "$sim_fw/button_led-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_runtime.py::test_button_led_announces_both_topics"
      "$root/examples/tests/test_examples_simavr_runtime.py::test_button_led_publishes_button_and_takes_led"
    )
  fi
  if ! skip_example arduino_servo; then
    cp "$build/arduino_servo/uno/arduino_servo.ino.elf" "$sim_fw/servo-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_runtime.py::test_servo_announces_its_servo_subscription"
      "$root/examples/tests/test_examples_simavr_runtime.py::test_servo_takes_float_without_an_error"
    )
  fi
  if ! skip_example arduino_range; then
    cp "$build/arduino_range/uno/arduino_range.ino.elf" "$sim_fw/range-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_runtime.py::test_range_announces_its_range_topic"
      "$root/examples/tests/test_examples_simavr_runtime.py::test_range_publishes_one_metre"
    )
  fi
  if ! skip_example arduino_tutorial; then
    cp "$build/arduino_tutorial/uno/arduino_tutorial.ino.elf" "$sim_fw/tutorial-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_runtime.py::test_tutorial_announces_count_and_led"
      "$root/examples/tests/test_examples_simavr_runtime.py::test_tutorial_publishes_count_and_takes_led"
    )
  fi
  # The service sketch serves reset and calls trigger: the walk declares
  # both, the host call reads the MCU answer, and the MCU call arrives back.
  if ! skip_example arduino_service; then
    cp "$build/arduino_service/uno/arduino_service.ino.elf" "$sim_fw/service-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_service.py::test_service_walk_declares_reset_and_trigger"
      "$root/examples/tests/test_examples_simavr_service.py::test_reset_call_round_trip_and_trigger_call"
    )
  fi
  # The declare-list sketches name their topics in an R2S_TOPICS list: the
  # static pair matches the minimal one, the xmacro pair publishes battery
  # and greeting and takes cmd_vel and joints in C and C++, and the custom
  # one publishes the interface package's own reading.
  if ! skip_example arduino_static; then
    cp "$build/arduino_static/uno/arduino_static.ino.elf" "$sim_fw/static-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_static.py::test_static_example_announces_battery_and_cmd_vel"
      "$root/examples/tests/test_examples_simavr_static.py::test_static_example_publishes_battery_and_takes_twist"
    )
  fi
  if ! skip_example arduino_xmacro; then
    cp "$build/arduino_xmacro/uno/arduino_xmacro.ino.elf" "$sim_fw/xmacro-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_static.py::test_xmacro_announces_four_topics"
      "$root/examples/tests/test_examples_simavr_static.py::test_xmacro_publishes_both_and_takes_both"
    )
  fi
  if ! skip_example arduino_xmacro_c; then
    cp "$build/arduino_xmacro_c/uno/arduino_xmacro_c.ino.elf" "$sim_fw/xmacro_c-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_static.py::test_xmacro_c_announces_four_topics"
      "$root/examples/tests/test_examples_simavr_static.py::test_xmacro_c_publishes_both_and_takes_both"
    )
  fi
  if ! skip_example arduino_xmacro_custom; then
    cp "$build/arduino_xmacro_custom/uno/arduino_xmacro_custom.ino.elf" "$sim_fw/xmacro_custom-atmega328p.elf" || status=1
    sim_tests+=(
      "$root/examples/tests/test_examples_simavr_static.py::test_custom_xmacro_announces_reading"
      "$root/examples/tests/test_examples_simavr_static.py::test_custom_xmacro_reading_counts_up"
    )
  fi
  if [ "${#sim_tests[@]}" -gt 0 ]; then
    R2S_SIMAVR_BIN="$sim_harness/r2s_simavr" R2S_SIMAVR_FW="$sim_fw" \
      python3 -m pytest "${sim_tests[@]}" -q || status=1
  fi
  if [ "$action_built" = 1 ]; then
    R2S_SIMAVR_BIN="$sim_harness/r2s_simavr" R2S_SIMAVR_FW="$sim_fw" \
      python3 -m pytest "$root/examples/tests/test_examples_simavr_action.py" -q || status=1
  fi
  # The cmake firmware proves the interrupt-fed ring: host frames arrive
  # while its publishes busy-wait on the transmitter, so a polled reader
  # would lose bytes and the heartbeat counters would fail the test.
  if ! skip_example cmake_minimal; then
    cp "$build/cmake_minimal/hello_cmake" "$sim_fw/cmake-atmega328p.elf" || status=1
    R2S_SIMAVR_BIN="$sim_harness/r2s_simavr" R2S_SIMAVR_FW="$sim_fw" \
      python3 -m pytest "$root/examples/tests/test_cmake_rx_ring_simavr.py" -q || status=1
  fi
  rm -rf "$sim_fw" || status=1
fi

exit "$status"

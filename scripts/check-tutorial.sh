#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The tutorial check: the path docs/tutorial.md prints, on an emulated Uno.
# The sketch compiles against the staged library, runs on the simavr harness,
# and the bridge announces its topics. The check reads one counter value off
# /count, starts the page's host node, and reads back what it publishes on
# /led, so the page cannot rot while the code moves. The IDE upload line and
# the service-example reply stay as printed: no harness run reproduces them.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2

# One isolation slot per run: a leased DDS domain, so parallel runs on the
# shared host never see each other's topics. Held for the whole check.
if [ -z "${R2S_TUTORIAL_LEASED:-}" ]; then
  exec env R2S_TUTORIAL_LEASED=1 bash "$root/scripts/e2e-lease.sh" \
    bash "$root/scripts/check-tutorial.sh" "$@"
fi
[ "$#" -eq 0 ] || { echo "usage: scripts/check-tutorial.sh" >&2; exit 2; }

# The tutorial commands below stay quoted in docs/tutorial.md. A renamed
# command fails here, naming the missing line.
anchors=(
  "ros2 launch r2s_bridge r2s_bridge.launch.py"
  "ros2 topic echo /count"
  "host_talk.py"
  "ros2 topic echo /led"
  "ros2 service call /reset"
)
for anchor in "${anchors[@]}"; do
  grep -qF "$anchor" docs/tutorial.md || { echo "check-tutorial: docs/tutorial.md lacks '$anchor'" >&2; exit 1; }
done
echo "check-tutorial: the page names every checked command"

# The page prints two files byte for byte; a drifted block fails here, so a
# page-only edit cannot rot what the scripts suite alone used to check.
python3 tools/test_tutorial_files.py || exit 1
echo "check-tutorial: the page blocks match their files"

command -v colcon >/dev/null 2>&1 || { echo "colcon not found: run it in a ROS container"; exit 1; }
: "${ROS_DISTRO:?ROS_DISTRO is not set: run it in a ROS container}"
if [ -z "${AMENT_PREFIX_PATH:-}" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
  # shellcheck source=/dev/null
  set +u
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
fi
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/tutorial
# One lock for the work directory, held for the whole run: a direct run and
# a suite run of one tree must not write the same firmware at once.
if [ -z "${R2S_TUTORIAL_LOCKED:-}" ]; then
  mkdir -p "$build" || exit 1
  exec env R2S_TUTORIAL_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$build.lock" \
    bash "$root/scripts/check-tutorial.sh"
fi
rm -rf "$build"
mkdir -p "$build" || exit 1

# The generator install the page's workspace section starts from.
python3 -m pip install --quiet ./gen || exit 1
case ":$PATH:" in
  *":$HOME/.local/bin:"*) ;;
  *) export PATH="$HOME/.local/bin:$PATH" ;;
esac
r2s-gen version || exit 1

# The bridge build the page runs, from the repo root, exactly as documented.
colcon build --base-paths core cpp ports/arduino bridge gen rosidl --packages-up-to r2s_core r2s_cpp r2s_arduino r2s_bridge r2s_gen r2s_rosidl --build-base "$build/bridge/build" --install-base "$build/bridge/install" --cmake-args -DBUILD_TESTING=OFF || exit 1
# shellcheck source=/dev/null
set +u
source "$build/bridge/install/setup.bash"
set -u

# The tutorial sketch, compiled against the staged library the way the page
# compiles it: the IDE installs the same files through the Library Manager.
work=$build/work
lib=$work/lib
rm -rf "$work"
mkdir -p "$work" || exit 1
ros2 run r2s_gen r2s-arduino library --out "$lib" || exit 1
ros2 run r2s_gen r2s-arduino compile --library "$lib" \
  --fqbn arduino:avr:uno --out "$work/tutorial" \
  examples/arduino_tutorial || exit 1
elf=$work/tutorial/arduino_tutorial.ino.elf
[ -f "$elf" ] || { echo "check-tutorial: the page compiled no firmware at $elf" >&2; exit 1; }

# The harness the page's board runs as, built by its own script, which stays
# the single description of how it builds.
R2S_BUILD_DIR=$PWD/build bash tests/harness/simavr/run.sh --build-only || exit 1
sim=build/harness/simavr/r2s_simavr
[ -x "$sim" ] || { echo "check-tutorial: no harness at $sim" >&2; exit 1; }

sim_pid=""
bridge_pid=""
host_pid=""
killtree() {
  # A bare kill leaves the launch wrapper's node child orphaned, announcing
  # dead topics into the next leg: TERM the tree and wait it out instead.
  [ -z "${1:-}" ] || bash "$root/scripts/kill-tree.sh" "$1"
}
cleanup() {
  [ -z "${host_pid:-}" ] || killtree "$host_pid"
  [ -z "${bridge_pid:-}" ] || killtree "$bridge_pid"
  [ -z "${sim_pid:-}" ] || killtree "$sim_pid"
}
trap cleanup EXIT

"$sim" --mcu atmega328p --firmware "$elf" --run-ms 300000 >"$work/simavr.log" 2>&1 &
sim_pid=$!
pty=""
for _ in $(seq 1 40); do
  pty=$(grep -m1 "r2s_simavr: pty=" "$work/simavr.log" 2>/dev/null || true)
  pty=${pty##*=}
  case "$pty" in /dev/*) break ;; *) pty="" ;; esac
  sleep 0.5
done
[ -n "$pty" ] || { echo "check-tutorial: the harness announced no pty" >&2; exit 1; }
echo "check-tutorial: firmware on $pty"

# The bridge the page launches, on the emulated port.
export ROS_DOMAIN_ID=${R2S_E2E_DOMAIN_ID:?e2e-lease.sh provides it}
ros2 launch r2s_bridge r2s_bridge.launch.py port:="$pty" >"$work/bridge.log" 2>&1 &
bridge_pid=$!
seen=""
for _ in $(seq 1 60); do
  seen=$(ros2 topic list 2>/dev/null || true)
  case "$seen" in *"/count"*) break ;; *) seen="" ;; esac
  sleep 1
done
[ -n "$seen" ] || { echo "check-tutorial: /count never appeared" >&2; exit 1; }
for topic in /count /led /diagnostics /parameter_events /rosout; do
  echo "$seen" | grep -qx "$topic" || { echo "check-tutorial: $topic never appeared" >&2; exit 1; }
done
echo "check-tutorial: topics announced"
echo "$seen"

# The counter the page reads: one value proves the board publishes.
bash scripts/with-retry.sh --tries 3 --timeout 20 --out "$work/count.txt" -- \
  ros2 topic echo /count std_msgs/msg/UInt32 --once || exit 1
grep -Eq '^data: [0-9]+$' "$work/count.txt" || { echo "check-tutorial: the echo held no counter" >&2; exit 1; }
cat "$work/count.txt"

# The page's host node, answering the counter with the LED state.
python3 examples/arduino_tutorial/host_talk.py >"$work/host.log" 2>&1 &
host_pid=$!
bash scripts/with-retry.sh --tries 5 --timeout 20 --out "$work/led.txt" -- \
  ros2 topic echo /led std_msgs/msg/Bool --once || exit 1
grep -Eq 'data: (true|false)' "$work/led.txt" || { echo "check-tutorial: the LED topic held no reading" >&2; exit 1; }
cat "$work/led.txt"
echo "check-tutorial: the tutorial path is green"

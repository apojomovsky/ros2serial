#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Bloom-shaped check: build every released package from its own directory.
#
# Bloom builds a package from its own directory, so a package that builds
# only inside the full checkout still passes CI. This script copies each
# released package's directory alone, plus its declared dependencies
# installed from their own isolated builds, into a fresh workspace, builds
# there, runs the package's tests and installed entry points, and fails on
# any path outside the copy. A consumer project then links the installed
# bridge the way a downstream package does. Vector conformance stays a
# checkout-CI job: the staged copy carries no spec/vectors, so the
# vector-driven tests skip here by design and run where the checkout exists.
# CI runs it in a clean ROS base image on version tags; locally the dev
# image also serves, since it is a superset.
# Usage: scripts/isolated-package-build.sh
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
command -v colcon >/dev/null 2>&1 || { echo "colcon not found: run it in a ROS container"; exit 1; }
: "${ROS_DISTRO:?ROS_DISTRO is not set: run it in a ROS container}"
[ "$#" -eq 0 ] || { echo "usage: scripts/isolated-package-build.sh"; exit 2; }
workspace=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/isolated
# Downstream test tooling resolves its build dir from R2S_BUILD_DIR: export
# the default, so an ad-hoc run without it still skips cleanly instead of
# failing to locate a repository.
export R2S_BUILD_DIR="$workspace"
# One isolation slot per run: a leased DDS domain, so concurrent suites never
# see each other's nodes. Held for the whole run, exactly like the farm
# check, whose bridge job joins real nodes.
if [ -z "${R2S_E2E_LEASED:-}" ]; then
  exec env R2S_E2E_LEASED=1 R2S_E2E_DOMAIN_BASE=${R2S_E2E_DOMAIN_BASE:-0} \
    bash "$root/scripts/e2e-lease.sh" bash "$root/scripts/isolated-package-build.sh"
fi
# One lock for the isolated workspaces, held for the entire run: a direct run
# and a suite run of one tree must not write the same binaries.
if [ -z "${R2S_ISOLATED_LOCKED:-}" ]; then
  mkdir -p "$workspace" || exit 1
  exec env R2S_ISOLATED_LOCKED=1 bash "$root/scripts/with-build-lock.sh" "$workspace/.lock" \
    bash "$root/scripts/isolated-package-build.sh"
fi
mkdir -p "$workspace" || exit 1
export ROS_DOMAIN_ID=${R2S_E2E_DOMAIN_ID:?e2e-lease.sh provides it}
echo "== isolated build isolation: ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "== isolated build: $ROS_DISTRO"
if [ -z "${AMENT_PREFIX_PATH:-}" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
  set +u
  # shellcheck source=/dev/null
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
fi

# Each released package and the checkout directory bloom hands the release
# build, in dependency order: a package only needs the installs before it.
PACKAGES="
r2s_core core
r2s_cpp cpp
r2s_arduino ports/arduino
r2s_gen gen
r2s_rosidl rosidl/r2s_rosidl
r2s_bridge bridge/r2s_bridge
"

# The leaf directory each package stages under: the package's own tests
# locate their checkout from their parents, so the copy keeps its leaf name.
leaf_of() {
  case $1 in
    */*) echo "${1##*/}" ;;
    *) echo "$1" ;;
  esac
}

# A path outside the staged copy: the build inputs must never name the
# checkout they were copied from, so any reference to it fails the package.
# The grep covers the checkout root, not just the staged directory: a build
# naming a sibling tree fails the gate too. Both workspaces stage outside
# the checkout, the default under the user's cache and the CI one under /tmp.
assert_no_checkout_references() {
  name=$1
  dir=$2
  stage=$3
  if grep -rFa -e "$root/" "$stage/build" "$stage/log" "$prefix" 2>/dev/null; then
    echo "isolated: $name reaches outside its staged copy ($root/$dir)" >&2
    exit 1
  fi
}

prefix=$workspace/install
mkdir -p "$prefix" || exit 1
while read -r name dir; do
  [ -n "${name:-}" ] || continue
  echo "== isolated: $name from $dir"
  stage=$workspace/$name
  rm -rf "$stage"
  mkdir -p "$stage/src" "$stage/build" "$stage/log" || exit 1
  cp -a "$root/$dir" "$stage/src/$(leaf_of "$dir")" || exit 1
  # Bytecode and test caches stay behind: bloom builds from the tracked
  # sources, and a copied __pycache__ would both smuggle checkout paths into
  # the build outputs and confuse tracebacks with stale filenames.
  find "$stage/src" \( -name '__pycache__' -o -name '*.egg-info' -o -name '.pytest_cache' \) \
    -exec rm -rf {} + || exit 1
  # A symlink could smuggle the checkout back in, so the staged copy carries
  # none: today no released package ships one, and a new one fails loudly.
  if [ -n "$(find "$stage/src" -type l)" ]; then
    echo "isolated: $name stages a symlink pointing outside its copy" >&2
    exit 1
  fi
  # The underlay is the ROS distribution plus the isolated installs so far:
  # a declared in-repo dependency resolves to its own isolated build.
  if [ -f "$prefix/setup.bash" ]; then
    # shellcheck source=/dev/null
    set +u
    source "$prefix/setup.bash"
    set -u
  fi
  rosdep install --from-paths "$stage/src" --ignore-src -r -y \
    --rosdistro "$ROS_DISTRO" || exit 1
  colcon --log-base "$stage/log" build \
    --base-paths "$stage/src" \
    --build-base "$stage/build" \
    --install-base "$prefix" \
    --event-handlers console_direct+ || exit 1
  # Plain colcon test picks the runner from the package metadata, the way the
  # farm and the release run it: setup.py names pytest, so no flag may force
  # the runner here, or a repeat of #1003 would pass this check and fail there.
  colcon --log-base "$stage/log" test \
    --base-paths "$stage/src" \
    --build-base "$stage/build" \
    --install-base "$prefix" \
    --event-handlers console_direct+ \
    --return-code-on-test-failure || exit 1
  colcon test-result --test-result-base "$stage/build" --all --verbose || exit 1
  assert_no_checkout_references "$name" "$dir" "$stage"
done <<<"$PACKAGES"

# Smoke the installed entry points: the generator reports the repository
# version, the bridge package installed its component and executable.
# shellcheck source=/dev/null
set +u
source "$prefix/setup.bash"
set -u
version=$(tr -d '[:space:]' <"$root/VERSION")
generator=$prefix/r2s_gen/lib/r2s_gen/r2s-gen
[ -x "$generator" ] || { echo "isolated: no installed r2s-gen at $generator"; exit 1; }
printed=$("$generator" version) || exit 1
echo "$printed"
grep -q "r2s-gen $version" <<<"$printed" || { echo "isolated: installed r2s-gen is not $version"; exit 1; }
[ -f "$prefix/r2s_core/share/r2s_core/core/src/session.c" ] \
  || { echo "isolated: no installed core sources"; exit 1; }
[ -f "$prefix/r2s_cpp/share/r2s_cpp/cpp/src/runtime.cpp" ] \
  || { echo "isolated: no installed C++ layer"; exit 1; }
[ -f "$prefix/r2s_arduino/share/r2s_arduino/ports/arduino/r2s_arduino_port.cpp" ] \
  || { echo "isolated: no installed Arduino port"; exit 1; }
framing=$(ls "$prefix"/r2s_core/lib/libr2s_core_framing.* 2>/dev/null | head -n 1)
[ -n "${framing:-}" ] || { echo "isolated: no installed framing library"; exit 1; }
echo "isolated: framing library $framing"
# The installed generator stages a library from the installed firmware
# shares, proving r2s-arduino works without the checkout trees. A staged
# library carries no examples in isolation: the Arduino package installs them
# only from a checkout, and the release ZIP ships the sketches instead.
library=$workspace/library
# A re-run stages into a fresh directory: r2s-arduino refuses an existing one.
rm -rf "$library"
"$prefix/r2s_gen/lib/r2s_gen/r2s-arduino" library --out "$library" || exit 1
[ -f "$library/src/session.c" ] || { echo "isolated: staged library has no session.c"; exit 1; }
[ -f "$prefix/r2s_rosidl/share/r2s_rosidl/cmake/r2s_generate_firmware.cmake" ] \
  || { echo "isolated: no installed r2s_rosidl helper"; exit 1; }
[ -d "$prefix/r2s_bridge/share/r2s_bridge" ] || { echo "isolated: no installed r2s_bridge share"; exit 1; }
# The bridge node spins instead of answering --help, so the executable bit
# and the component library are the equivalent smoke.
[ -x "$prefix/r2s_bridge/lib/r2s_bridge/bridge" ] || { echo "isolated: no installed bridge executable"; exit 1; }
[ -f "$prefix/r2s_bridge/lib/libr2s_bridge_component.so" ] \
  || { echo "isolated: no installed bridge component"; exit 1; }
# A downstream project finds the installed bridge and links it: the exported
# target must bring every package its link interface names (#1218). It builds
# from the staged copy, so the checkout stays out of this check too.
consumer=$workspace/consumer
rm -rf "$consumer"
cmake -S "$workspace/r2s_bridge/src/r2s_bridge/test/consumer" -B "$consumer" \
  || { echo "isolated: a consumer of the installed r2s_bridge does not configure"; exit 1; }
cmake --build "$consumer" \
  || { echo "isolated: a consumer of the installed r2s_bridge does not build"; exit 1; }
echo "== isolated: ok"

#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build the bridge libFuzzer targets and run each over its seed corpus, then
# fuzz it. Usage: fuzz-bridge.sh; env TARGET picks one target
# (bridge_session, bridge_converter, bridge_router), default all; env R2S_FUZZ_SECONDS
# sets the fuzz time per target, default 60; 0 only runs the seeds.
# R2S_FUZZ_ARTIFACTS_DIR keeps whatever libFuzzer adds beyond the copied
# seeds under that directory for upload: crashers (crash, timeout, OOM and
# leak inputs) under crashers/<target>, other new inputs under
# new-inputs/<target>. R2S_FUZZ_CORPUS_CACHE names the nightly per-target
# caches: each target folds its cached inputs back in with -merge=1 before
# it starts mutating. Every run prints its seed; R2S_FUZZ_SEED replays a
# printed seed, and an unset seed picks a fresh one (fuzz.sh exports the
# seed it printed, so one run shares it). Exits 1 on any build, seed or crash.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
command -v clang++ >/dev/null 2>&1 || { echo "clang++ not found: run it in the dev image" >&2; exit 1; }
command -v cmake >/dev/null 2>&1 || { echo "cmake not found: run it in the dev image" >&2; exit 1; }
if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
  [ -n "${ROS_DISTRO:-}" ] || { echo "ROS_DISTRO is not set: run it in a ROS container" >&2; exit 1; }
  [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ] || { echo "no ROS setup at /opt/ros/$ROS_DISTRO" >&2; exit 1; }
  set +u
  # shellcheck source=/dev/null
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
fi

# A stale seed next to a changed vector must fail here, not fuzz silently.
python3 tools/fuzz_corpus.py --check || exit 1

build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/fuzz-bridge
read -ra targets <<<"${TARGET:-bridge_session bridge_converter bridge_router}"
build_targets=()
for target in "${targets[@]}"; do
  case "$target" in
    bridge_session | bridge_converter | bridge_router) build_targets+=("fuzz_$target") ;;
    *)
      echo "unknown bridge fuzz target '$target'"
      exit 1
      ;;
  esac
done
seconds=${R2S_FUZZ_SECONDS:-60}
artifacts=${R2S_FUZZ_ARTIFACTS_DIR:-}
cache=${R2S_FUZZ_CORPUS_CACHE:-}
# Same seed contract as fuzz.sh; fuzz.sh exports its seed first, so a full
# run fuzzes the core and the bridge targets from one printed seed.
seed=${R2S_FUZZ_SEED:-$RANDOM}
echo "-- fuzz: seed $seed (replay with R2S_FUZZ_SEED=$seed)"
export R2S_FUZZ_SEED="$seed"
export LSAN_OPTIONS="suppressions=$root/bridge/lsan_suppressions.txt"
export UBSAN_OPTIONS="print_stacktrace=1"

# Timing ledger shared with fuzz.sh: rows append to the same report as
# each target finishes, so a timed-out run still shows what ran. The
# header goes down only when the core script did not write one first.
timings_md=""
if [ -n "$artifacts" ]; then
  mkdir -p "$artifacts" || exit 1
  timings_md="$artifacts/fuzz-timings.md"
  if [ ! -f "$timings_md" ]; then
    {
      echo "# Fuzz timings (seed $seed, ${seconds}s per target)"
      echo
      echo "| target | build_s | merge_s | fuzz_s | total_s |"
      echo "|---|---|---|---|---|"
    } >"$timings_md" || exit 1
  fi
fi
# $1: target label, $2: build seconds, $3: merge seconds, $4: fuzz seconds.
record_timing() {
  total=$(($2 + $3 + $4))
  echo "-- fuzz: $1 wall ${total}s (build ${2}s, merge ${3}s, fuzz ${4}s)"
  if [ -n "$timings_md" ]; then
    printf '| %s | %s | %s | %s | %s |\n' "$1" "$2" "$3" "$4" "$total" >>"$timings_md"
  fi
}

bridge_build_start=$SECONDS
mkdir -p "$build" || exit 1
# The bridge links the installed r2s_core package, so the fuzz build
# installs it to a prefix first and configures the bridge against it.
prefix="$build/prefix"
# The project's interpreter, named explicitly (see scripts/r2s-python.sh).
r2s_python=$(bash "$root/scripts/r2s-python.sh") || exit 1
cmake -S "$root/core" -B "$build/r2s_core" -DPython3_EXECUTABLE="$r2s_python" \
  -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ \
  -DCMAKE_C_FLAGS="-O1 -g" -DCMAKE_CXX_FLAGS="-O1 -g" \
  -DCMAKE_BUILD_TYPE=Release -DR2S_WERROR=ON \
  -DCMAKE_INSTALL_PREFIX="$prefix" >/dev/null || {
  echo "-- fuzz-bridge: r2s_core configure FAILED"
  exit 1
}
cmake --build "$build/r2s_core" --target r2s_core_framing -j"$(nproc)" >/dev/null || {
  echo "-- fuzz-bridge: r2s_core build FAILED"
  exit 1
}
cmake --install "$build/r2s_core" >/dev/null || {
  echo "-- fuzz-bridge: r2s_core install FAILED"
  exit 1
}
cmake -S bridge/r2s_bridge -B "$build" \
  -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ \
  -DCMAKE_C_FLAGS="-O1 -g" -DCMAKE_CXX_FLAGS="-O1 -g" \
  -DCMAKE_PREFIX_PATH="$prefix" \
  -DR2S_BRIDGE_FUZZ=ON -DBUILD_TESTING=OFF -DR2S_WERROR=ON >/dev/null || {
  echo "-- fuzz-bridge: configure FAILED"
  exit 1
}
cmake --build "$build" --target "${build_targets[@]}" bridge_seed_probe -j"$(nproc)" || {
  echo "-- fuzz-bridge: build FAILED"
  exit 1
}

# The probe first: the fuzz runs accept a refusal, so a transcript that
# never connects or a seed that never converts would pass silently.
"$build/bridge_seed_probe" bridge/r2s_bridge/fuzz/corpus/bridge_session \
  bridge/r2s_bridge/fuzz/corpus/bridge_converter \
  bridge/r2s_bridge/fuzz/corpus/bridge_router || {
  echo "-- fuzz-bridge: seed probe FAILED"
  exit 1
}
record_timing "bridge_build" "$((SECONDS - bridge_build_start))" 0 0

failed=()
# Whatever libFuzzer adds beyond the copied seeds is only kept when the
# caller names a directory for it. Crashers (crash, timeout, OOM and leak
# inputs) land apart from ordinary new inputs, so the CI uploads each under
# its own artifact name.
harvest_bridge_work() {
  # The merge-fail path below calls this too: a cached input that crashes
  # the new binary is the reproducer, so it lands under crashers instead
  # of dying with the scratch directory.
  if [ -n "$artifacts" ] && [ -d "$work" ]; then
    crashers=0
    kept=0
    for entry in "$work"/*; do
      name=${entry##*/}
      [ -e "$corpus/$name" ] && continue
      case "$name" in
        crash-* | timeout-* | oom-* | leak-*)
          mkdir -p "$artifacts/crashers/$target" || exit 1
          cp "$entry" "$artifacts/crashers/$target/$name" || exit 1
          crashers=$((crashers + 1))
          ;;
        *)
          mkdir -p "$artifacts/new-inputs/$target" || exit 1
          cp "$entry" "$artifacts/new-inputs/$target/$name" || exit 1
          kept=$((kept + 1))
          ;;
      esac
    done
    echo "-- fuzz: $target kept $crashers crashers and $kept new inputs in $artifacts"
  fi
}
for target in "${targets[@]}"; do
  binary="$build/fuzz_$target"
  corpus="bridge/r2s_bridge/fuzz/corpus/$target"
  echo "-- fuzz: $target"
  work=$(mktemp -d) || exit 1
  cp "$corpus"/* "$work"/ || {
    echo "-- fuzz: $target corpus copy FAILED"
    failed+=("$target")
    rm -rf "$work"
    continue
  }
  ok=1
  merge_secs=0
  if [ -n "$cache" ] && [ -d "$cache/$target" ] && [ -n "$(ls -A "$cache/$target")" ]; then
    echo "-- fuzz: $target merging cached corpus"
    merge_start=$SECONDS
    "$binary" -merge=1 -seed="$seed" -artifact_prefix="$work/" "$work" "$cache/$target" || {
      echo "-- fuzz: $target merge FAILED"
      failed+=("$target")
      record_timing "$target" 0 "$((SECONDS - merge_start))" 0
      harvest_bridge_work
      rm -rf "$work"
      ok=0
      continue
    }
    merge_secs=$((SECONDS - merge_start))
  fi
  run_secs=0
  if [ "$ok" = 1 ] && [ "$seconds" = 0 ]; then
    run_start=$SECONDS
    "$binary" -runs=0 -timeout=30 -seed="$seed" -artifact_prefix="$work/" "$work" || {
      echo "-- fuzz: $target seed FAILED"
      failed+=("$target")
      ok=0
    }
    run_secs=$((SECONDS - run_start))
  elif [ "$ok" = 1 ]; then
    run_start=$SECONDS
    "$binary" -max_total_time="$seconds" -timeout=30 -print_final_stats=1 -seed="$seed" -artifact_prefix="$work/" "$work" || {
      echo "-- fuzz: $target fuzz FAILED"
      failed+=("$target")
      ok=0
    }
    run_secs=$((SECONDS - run_start))
  fi
  record_timing "$target" 0 "$merge_secs" "$run_secs"
  harvest_bridge_work
  rm -rf "$work"
  [ "$ok" = 1 ] && echo "-- fuzz: $target ok"
done
if [ "${#failed[@]}" -gt 0 ]; then
  echo "bridge fuzz targets failed: ${failed[*]}"
  exit 1
fi

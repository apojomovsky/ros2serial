#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build the libFuzzer targets and run each over its seed corpus, then fuzz it.
# Usage: fuzz.sh; env TARGET picks one target (framer, rcobs_decode, session,
# codec, bridge_session, bridge_converter), default all; env R2S_FUZZ_SECONDS
# sets the fuzz time per target,
# default 60; 0 only runs the seeds. R2S_FUZZ_COVERAGE=1 additionally replays
# the committed seeds under gcov and renders tools/fuzz_coverage.py's report;
# the session floors below gate that report, everything else never gates.
# R2S_FUZZ_ARTIFACTS_DIR keeps whatever libFuzzer
# adds beyond the copied seeds under that directory for upload: crashers
# (crash, timeout, OOM and leak inputs) under crashers/<target>, other new
# inputs under new-inputs/<target>; without it the scratch copy is deleted.
# R2S_FUZZ_CORPUS_CACHE names a directory of per-target caches the nightly
# run keeps: before fuzzing, each target folds its cached inputs back in
# with -merge=1, so one night starts where the last one left off. Every run
# prints its seed; R2S_FUZZ_SEED replays a printed seed, and an unset seed
# picks a fresh one. Exits 1 on any build, seed or crash.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
build=${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/fuzz
read -ra targets <<<"${TARGET:-framer rcobs_decode session codec bridge_session bridge_converter bridge_router}"
core_targets=()
bridge_targets=()
for target in "${targets[@]}"; do
  case "$target" in
    bridge_session | bridge_converter | bridge_router) bridge_targets+=("$target") ;;
    *) core_targets+=("$target") ;;
  esac
done
seconds=${R2S_FUZZ_SECONDS:-60}
coverage=${R2S_FUZZ_COVERAGE:-0}
artifacts=${R2S_FUZZ_ARTIFACTS_DIR:-}
cache=${R2S_FUZZ_CORPUS_CACHE:-}
# One seed per run, shared with the bridge script below: a printed seed
# replays the exact mutation sequence, while an unset seed keeps the nightly
# exploring fresh inputs instead of repeating the PR smoke.
seed=${R2S_FUZZ_SEED:-$RANDOM}
echo "-- fuzz: seed $seed (replay with R2S_FUZZ_SEED=$seed)"
export R2S_FUZZ_SEED="$seed"

# Timing ledger: every finished target appends one row to the shared
# report as it completes, so a timed-out run still leaves the rows of
# the targets that ran. The header goes down once, even across the
# nightly's two invocations sharing one artifacts directory.
timings_md=""
if [ -n "$artifacts" ]; then
  mkdir -p "$artifacts" || exit 1
  timings_md="$artifacts/fuzz-timings.md"
  if [ ! -f "$timings_md" ]; then
    {
      echo "# Fuzz timings (seed $seed, ${seconds}s per target)"
      echo
      echo "Bridge target rows count merge and fuzz only; the shared"
      echo "configure and build land in bridge_build. Rows ending in"
      echo "_coverage hold that target's seeds-only pass in build_s."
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

# The core feature flags shared with the host build: core/features.env
# holds one macro per line, so the targets meet the same flags as the
# unit tests instead of restating them here.
defines=()
while IFS='=' read -r name value; do
  case "$name" in '' | '#'*) continue ;; esac
  if [ "$value" = 1 ]; then
    defines+=("-D$name")
  else
    defines+=("-D$name=$value")
  fi
done <"$root/core/features.env"
[ "${#defines[@]}" -gt 0 ] || {
  echo "core/features.env holds no feature macros"
  exit 1
}

# A stale seed next to a changed vector must fail here, not fuzz silently.
python3 tools/fuzz_corpus.py --check || exit 1

mkdir -p "$build" || exit 1
failed=()
# The probe first: the fuzzer accepts a refusal, so a table or seed header
# that decodes to nothing would pass every target silently.
probe="$build/seed_probe"
# shellcheck disable=SC2086 # sources holds several files.
codec_sources="core/src/codec.c core/src/float.c core/src/tx.c core/src/rcobs.c core/src/crc.c core/src/varint.c core/fuzz/publish_stubs.c"
clang -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow \
  -Wstrict-prototypes -Wmissing-prototypes -Wundef \
  "${defines[@]}" \
  -I core/include -fsanitize=address,undefined -fno-sanitize-recover=all \
  -fno-omit-frame-pointer -g -O1 core/fuzz/seed_probe.c $codec_sources -o "$probe" || exit 1
"$probe" core/fuzz/corpus/codec/* || exit 1
# Each target links the core files it exercises: the port stubs each target
# file defines are exactly the ones its set needs. The coverage step reuses
# the same sets, so one function names them.
target_sources() {
  case "$1" in
    framer) echo "core/src/framer.c core/src/rcobs.c core/src/crc.c" ;;
    rcobs_decode) echo "core/src/rcobs.c" ;;
    session) echo "core/src/"*.c ;;
    codec) echo "$codec_sources" ;;
    *)
      echo "unknown fuzz target '$1'"
      return 1
      ;;
  esac
}
# The codec decodes with R2S_MAX_NEST=2 from core/features.env; the nest-4
# build compiles the same target past it, so the deeper interpreter paths
# fuzz too. The -U drops the shared define first, because a second -D is a
# -Werror failure rather than a win under the warnings gate.
build_core_target() {
  # $1: fuzz source, $2: output binary, $3: extra clang defines or empty.
  # shellcheck disable=SC2086 # sources and extra hold several files.
  clang -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow \
    -Wstrict-prototypes -Wmissing-prototypes -Wundef \
    "${defines[@]}" \
    -I core/include -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=all \
    -fno-omit-frame-pointer -g -O1 $sources "$1" -o "$2" $3
}

run_core_target() {
  # $1: label, $2: binary, $3: corpus name, $4: build seconds. Fuzzing
  # writes new findings back into its corpus directory, so each target
  # runs on a scratch copy: the committed seeds stay byte-identical while
  # libFuzzer still runs every seed before it starts mutating. Crashers
  # land in the scratch copy too, never in the checkout.
  label=$1
  run_binary=$2
  corpus=$3
  build_secs=$4
  dict_flags=()
  if [ -f "$root/core/fuzz/fuzz_$corpus.dict" ]; then
    dict_flags=("-dict=$root/core/fuzz/fuzz_$corpus.dict")
  fi
  echo "-- fuzz: $label"
  work=$(mktemp -d) || exit 1
  cp "core/fuzz/corpus/$corpus"/* "$work"/
  # Whatever libFuzzer adds beyond the copied seeds is only kept when the
  # caller names a directory for it. Crashers (crash, timeout, OOM and leak
  # inputs) land apart from ordinary new inputs, so the CI uploads each
  # under its own artifact name. A regression becomes a permanent seed when
  # its author copies it to core/fuzz/corpus/<target>/regression_*.
  harvest_core_work() {
    # The merge-fail path below calls this too: a cached input that crashes
    # the new binary is the reproducer, so it lands under crashers instead
    # of dying with the scratch directory.
    if [ -n "$artifacts" ]; then
      crashers=0
      kept=0
      for entry in "$work"/*; do
        name=${entry##*/}
        [ -e "core/fuzz/corpus/$corpus/$name" ] && continue
        case "$name" in
          crash-* | timeout-* | oom-* | leak-*)
            mkdir -p "$artifacts/crashers/$corpus" || exit 1
            cp "$entry" "$artifacts/crashers/$corpus/$name" || exit 1
            crashers=$((crashers + 1))
            ;;
          *)
            mkdir -p "$artifacts/new-inputs/$corpus" || exit 1
            cp "$entry" "$artifacts/new-inputs/$corpus/$name" || exit 1
            kept=$((kept + 1))
            ;;
        esac
      done
      echo "-- fuzz: $label kept $crashers crashers and $kept new inputs in $artifacts"
    fi
  }
  # The nightly cache folds the last night's findings back in with -merge=1
  # before the run starts mutating, so discoveries persist across nights.
  merge_secs=0
  if [ -n "$cache" ] && [ -d "$cache/$corpus" ] && [ -n "$(ls -A "$cache/$corpus")" ]; then
    echo "-- fuzz: $label merging cached corpus"
    merge_start=$SECONDS
    "$run_binary" -merge=1 -seed="$seed" -artifact_prefix="$work/" "$work" "$cache/$corpus" || {
      echo "-- fuzz: $label merge FAILED"
      failed+=("$label")
      record_timing "$label" "$build_secs" "$((SECONDS - merge_start))" 0
      harvest_core_work
      rm -rf "$work"
      return 1
    }
    merge_secs=$((SECONDS - merge_start))
  fi
  ok=1
  run_start=$SECONDS
  if [ "$seconds" = 0 ]; then
    "$run_binary" -runs=0 -timeout=30 -seed="$seed" "${dict_flags[@]}" \
      -artifact_prefix="$work/" "$work" || {
      echo "-- fuzz: $label seed FAILED"
      failed+=("$label")
      ok=0
    }
  else
    "$run_binary" -max_total_time="$seconds" -timeout=30 -print_final_stats=1 \
      -seed="$seed" "${dict_flags[@]}" -artifact_prefix="$work/" "$work" || {
      echo "-- fuzz: $label fuzz FAILED"
      failed+=("$label")
      ok=0
    }
  fi
  record_timing "$label" "$build_secs" "$merge_secs" "$((SECONDS - run_start))"
  harvest_core_work
  rm -rf "$work"
  [ "$ok" = 1 ] && echo "-- fuzz: $label ok"
  return 0
}

for target in "${core_targets[@]}"; do
  sources=$(target_sources "$target") || {
    failed+=("$target")
    continue
  }
  source="core/fuzz/fuzz_$target.c"
  binary="$build/fuzz_$target"
  # The core's own flags (core/CMakeLists.txt), so the targets meet the same
  # warnings gate, plus the libFuzzer and sanitizer runtime they run under.
  build_start=$SECONDS
  build_core_target "$source" "$binary" "" || {
    echo "-- fuzz: $target build FAILED"
    failed+=("$target")
    continue
  }
  run_core_target "$target" "$binary" "$target" "$((SECONDS - build_start))" || continue
  if [ "$target" = codec ]; then
    nest4="$build/fuzz_codec_nest4"
    build_start=$SECONDS
    build_core_target "$source" "$nest4" "-UR2S_MAX_NEST -DR2S_MAX_NEST=4" || {
      echo "-- fuzz: codec_nest4 build FAILED"
      failed+=("codec_nest4")
      continue
    }
    run_core_target "codec_nest4" "$nest4" "codec" "$((SECONDS - build_start))" || continue
  fi
done
# The bridge targets build in the ROS image through their own script, which
# the same fuzz job runs here so one TARGET name reaches every target.
if [ "${#bridge_targets[@]}" -gt 0 ]; then
  TARGET=${bridge_targets[*]} bash scripts/fuzz-bridge.sh || failed+=(bridge)
fi
# Seed-corpus coverage, nightly only: replay the committed seeds under gcov
# and report which lines each target reaches. The session seeds must keep
# reaching the connected parsers, so the session floors fail the report when
# they slip; any other low percentage never fails, only a broken measurement
# does. The floor values live here and are pinned in
# tools/test_fuzz_coverage.py's SESSION_COVERAGE_FLOORS.
if [ "$coverage" = 1 ]; then
  command -v gcovr >/dev/null 2>&1 || { echo "gcovr not found: run it in the dev image" >&2; exit 1; }
  mkdir -p "$build/cov" || exit 1
  pairs=()
  floors=()
  for target in "${core_targets[@]}"; do
    cov_start=$SECONDS
    sources=$(target_sources "$target") || { failed+=("$target-coverage"); continue; }
    obj="$build/cov/$target/obj"
    # Fresh objects every run: a changed flag set would otherwise read old
    # notes against new counts and fail with a stamp mismatch.
    rm -rf "$obj"
    mkdir -p "$obj" || exit 1
    # shellcheck disable=SC2086 # sources holds several files.
    ok=1
    for src in $sources core/fuzz/fuzz_"$target".c core/fuzz/cov_driver.c; do
      # The objects carry absolute paths, so notes and counts land beside
      # them in $obj with no extra profile directory to confuse gcov.
      gcc -std=c99 -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow \
        -Wstrict-prototypes -Wmissing-prototypes -Wundef \
        "${defines[@]}" \
        -I core/include --coverage -O0 -g -c "$src" -o "$obj/$(basename "$src" .c).o" || ok=0
    done
    [ "$ok" = 1 ] || { echo "-- fuzz: $target coverage build FAILED"; failed+=("$target-coverage"); continue; }
    # shellcheck disable=SC2046 # one object per compiled source.
    gcc --coverage $(echo "$obj"/*.o) -o "$obj/cov_$target" || {
      echo "-- fuzz: $target coverage link FAILED"; failed+=("$target-coverage"); continue
    }
    "$obj/cov_$target" "core/fuzz/corpus/$target"/* || {
      echo "-- fuzz: $target coverage replay FAILED"; failed+=("$target-coverage"); continue
    }
    # One ruler per call, as the coverage gate does: only core/src lines
    # count, so the driver and the target harness never pad the figure.
    gcovr --config /dev/null --root "$root" --filter 'core/src/' \
      --object-directory "$obj" --json --output "$build/cov/$target.json" || {
      echo "-- fuzz: $target coverage report FAILED"; failed+=("$target-coverage"); continue
    }
    pairs+=(--target "$target" --summary "$build/cov/$target.json")
    if [ "$target" = session ]; then
      floors+=(--floor core/src/session.c=70 --floor core/src/services.c=40 --floor core/src/actions.c=60)
    fi
    record_timing "${target}_coverage" "$((SECONDS - cov_start))" 0 0
  done
  if [ "${#pairs[@]}" -gt 0 ]; then
    python3 tools/fuzz_coverage.py "${pairs[@]}" "${floors[@]}" --out "$build/fuzz-coverage.md" || {
      echo "fuzz coverage report FAILED"
      failed+=(coverage-report)
    }
  fi
  # The nightly uploads the report from the checkout, so a copy lands next
  # to the kept inputs whenever the caller names an artifacts directory.
  if [ -n "$artifacts" ]; then
    mkdir -p "$artifacts/coverage" || exit 1
    cp "$build/fuzz-coverage.md" "$build/cov/"*.json "$artifacts/coverage/" || {
      echo "fuzz coverage copy FAILED"
      failed+=(coverage-report)
    }
  fi
fi
if [ "${#failed[@]}" -gt 0 ]; then
  echo "fuzz targets failed: ${failed[*]}"
  exit 1
fi

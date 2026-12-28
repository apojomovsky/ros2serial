#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Nightly mutation testing: Mull over the core, the ROS-free bridge
# harness and the C++ layer harness, mutmut over the generator. Runs inside the docker/mutation
# image, never in a pull request check. The full run ends with a triage
# report in $R2S_MUTATION_OUT; a single suite (R2S_MUTATION_SUITE) leaves
# its normalized result and wall time behind for the report job to merge.
# A measured score below its floor in tools/robustness.yaml fails the run
# once the report is written, so the scheduled failure reporter files it.
# Raw tool outputs land next to the normalized inputs, so a wrong report
# bisects to the boundary instead of the triage script. Usage, from the
# repository root:
#   R2S_MUTATION_OUT=mutation-report bash scripts/run-mutation.sh
#   R2S_MUTATION_SUITE=core R2S_MUTATION_OUT=mutation-report bash scripts/run-mutation.sh
#   R2S_MUTATION_SUITE=gen-1 R2S_MUTATION_OUT=mutation-report bash scripts/run-mutation.sh
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
out=${R2S_MUTATION_OUT:-"$root/mutation-report"}
# The report directory is settled before any tool runs. Mull writes its
# reports only after the last mutant, so an unusable directory used to
# surface minutes later as an error naming a path nobody passed.
if ! mkdir -p "$out" 2>/dev/null || [ ! -d "$out" ] || [ ! -w "$out" ]; then
  echo "run-mutation.sh: report directory is not usable: $out" >&2
  exit 2
fi
# Absolute from here on: the bridge Mull loop runs in mutation/bridge, so
# every report, log and build path must survive that directory change.
out=$(cd "$out" && pwd) || exit 2
need() {
  command -v "$1" >/dev/null 2>&1 && return 0
  echo "run-mutation.sh: $1 not found: run inside the docker/mutation image" >&2
  return 1
}
need mull-runner && need mull-reporter && need mutmut && need cmake && need ninja || exit 2
# The bridge harness links gtest and yaml-cpp, which only the mutation
# image carries: headers are enough to check, cmake names the rest.
[ -f /usr/include/gtest/gtest.h ] && [ -f /usr/include/yaml-cpp/yaml.h ] || {
  echo "run-mutation.sh: gtest and yaml-cpp headers not found: run inside the docker/mutation image" >&2
  exit 1
}

# One suite, or all of them: the nightly matrix measures one suite per leg
# so each leg fits its own timeout, while a local run measures all four
# and gates on the merged triage report. The check names every suite, so a
# misspelled one fails here instead of measuring nothing.
suite=${R2S_MUTATION_SUITE:-all}
case "$suite" in
  all|core|bridge|cpp|gen|gen-[123]) ;;
  *)
    echo "run-mutation.sh: unknown suite: $suite (want all, core, bridge, cpp, gen or gen-1 to gen-3)" >&2
    exit 2
    ;;
esac
# The generator outgrew one leg, so gen-1 to gen-3 each measure a part of it
# and the merge scores the parts as one. mutmut numbers the mutants of every
# function from 1, so the last digit of that number deals each mutant to
# exactly one part, a new source file included, and spreads the mutants of a
# slow function over all three. Low digits are more common, hence the four
# digits of the first part: the largest part holds 36% of the mutants.
gen_parts=3
gen_part=
gen_mutants=()
case "$suite" in
  gen-1) gen_part=1 gen_mutants=('*__mutmut_*[0789]') ;;
  gen-2) gen_part=2 gen_mutants=('*__mutmut_*[123]') ;;
  gen-3) gen_part=3 gen_mutants=('*__mutmut_*[456]') ;;
esac
wants() { [ "$suite" = all ] || [ "${suite%-[123]}" = "$1" ]; }

# Shared by every Mull stage: mutants are injected at IR level, so the
# object files must carry the frontend's instrumentation.
plugin="-O0 -fpass-plugin=/usr/lib/mull-ir-frontend-18 -g -grecord-command-line"
# ctest entries with no built binary on purpose: script-driven checks, not
# executables. The guard test scripts/test_nightly_workflow.py keeps this
# list in sync with every binary-less entry, and the missing-binary loops
# below skip anything else with its name instead of failing the nightly.
script_tests="params_const_rejected|max_frame_warning"

# Each suite leaves its wall seconds behind as it finishes, so a leg the
# timeout cancels still reports the suites it measured before it stopped.
record_timing() {
  python3 - "$out" "$1" "$2" <<'EOF'
import json
import os
import sys

out, name, seconds = sys.argv[1], sys.argv[2], int(sys.argv[3])
path = os.path.join(out, "timings.json")
try:
    timings = json.load(open(path))
except (FileNotFoundError, ValueError):
    timings = {}
timings[name] = seconds
json.dump(timings, open(path, "w"), indent=2, sort_keys=True)
print(f"{name}: {seconds}s")
EOF
}

if wants core; then
# The core, built with the Mull frontend for LLVM 18: mutants are injected
# at IR level, so the object files must carry the frontend's instrumentation.
# The C++ check compiles the same headers, so both frontends carry the flag.
core_start=$SECONDS
build="$out/core-build"
# The project's interpreter, named explicitly (see scripts/r2s-python.sh).
r2s_python=$(bash "$root/scripts/r2s-python.sh") || exit 1
cmake -S core -B "$build" -G Ninja -DPython3_EXECUTABLE="$r2s_python" \
  -DCMAKE_C_COMPILER=clang-18 -DCMAKE_CXX_COMPILER=clang++-18 \
  -DCMAKE_C_FLAGS="$plugin" -DCMAKE_CXX_FLAGS="$plugin" -DR2S_WERROR=ON \
  >"$out/core-configure.log" 2>&1 || { cat "$out/core-configure.log"; exit 1; }
cmake --build "$build" >"$out/core-build.log" 2>&1 || { tail -20 "$out/core-build.log"; exit 1; }

# One binary per ctest case group, run from the repository root (the vector
# checks name their files relative to it). The must_fail harnesses fail by
# design, so Mull's baseline run would reject them: they test the Unity
# support macros, not product code, and stay out.
skip="bytes_mismatch|overrun_unnoticed|selftest_mismatch"
binaries=$(ctest --test-dir "$build" -N 2>/dev/null | sed -n 's/^ *Test *#*[0-9][0-9]*: //p' | cut -d. -f1 | sort -u \
  | grep -Ev "^($skip)$" | grep -Ev "^($script_tests)$" || true)
[ -n "$binaries" ] || { echo "run-mutation.sh: no test binaries found in $build" >&2; exit 1; }
# Mull discovers its configuration as mull.yml in the working directory,
# which is the repository root here (the vector checks name their files
# relative to it), so the file lives at the root and not beside the image.
# Mull joins --report-dir and --report-name itself, so the name stays bare:
# an absolute name makes the joined path relative to the working directory.
rm -f "$out/mull.sqlite"
for binary in $binaries; do
  path=$(find "$build" -name "$binary" -type f -executable | head -1)
  if [ -z "$path" ]; then
    echo "run-mutation.sh: binary not built: $binary, skipping" >&2
    continue
  fi
  mull-runner --allow-surviving --reporters SQLite --report-dir "$out" --report-name mull "$path" \
    >"$out/mull-$binary.log" 2>&1 || { tail -20 "$out/mull-$binary.log"; exit 1; }
done
mull-reporter --allow-surviving --reporters Elements --report-dir "$out" --report-name mull "$out/mull.sqlite" \
  >"$out/mull-reporter.log" 2>&1 || { tail -20 "$out/mull-reporter.log"; exit 1; }
python3 - "$out" <<'EOF'
import glob
import json
import os
import sys

out = sys.argv[1]
candidates = sorted(glob.glob(os.path.join(out, "*.json")))
if not candidates:
    sys.exit("run-mutation.sh: mull-reporter wrote no Elements report")
elements = json.load(open(candidates[0]))
surviving = {"Survived", "Timeout", "NoCoverage", "RuntimeError"}
mutants = []
for path, data in elements.get("files", {}).items():
    for mutant in data.get("mutants", []):
        status = mutant.get("status")
        if status == "Ignored":
            continue
        if status == "Killed":
            outcome = "killed"
        elif status in surviving:
            outcome = "survived"
        else:
            sys.exit(f"run-mutation.sh: unknown Mull status: {status}")
        line = mutant["location"]["start"]["line"]
        mutator = mutant.get("mutatorName", "unknown")
        mutants.append(
            {
                "id": f"core:{path}:{line}:{mutator}",
                "file": path,
                "line": line,
                "mutator": mutator,
                "outcome": outcome,
            }
        )
json.dump({"component": "core", "mutants": mutants}, open(os.path.join(out, "mull.json"), "w"), indent=2)
print(f"mull: {len(mutants)} mutants from {candidates[0]}")
EOF
record_timing core $((SECONDS - core_start))
fi

if wants bridge; then
# The bridge's ROS-free logic classes, from mutation/bridge: Mull runs one
# binary per harness test group, the same shape as the core loop. The run
# happens with mutation/bridge as the working directory, so its own
# mull.yml (which keeps the core sources and the system headers out of the
# bridge score) applies instead of the root one. The rclcpp shell around
# these classes has no harness yet and stays out of the score.
bridge_start=$SECONDS
bridge_build="$out/bridge-build"
cmake -S mutation/bridge -B "$bridge_build" -G Ninja -DCMAKE_C_COMPILER=clang-18 -DCMAKE_CXX_COMPILER=clang++-18 \
  -DCMAKE_C_FLAGS="$plugin" -DCMAKE_CXX_FLAGS="$plugin" \
  >"$out/bridge-configure.log" 2>&1 || { cat "$out/bridge-configure.log"; exit 1; }
cmake --build "$bridge_build" >"$out/bridge-build.log" 2>&1 || { tail -20 "$out/bridge-build.log"; exit 1; }
bridge_binaries=$(ctest --test-dir "$bridge_build" -N 2>/dev/null | sed -n 's/^ *Test *#*[0-9][0-9]*: //p' | cut -d. -f1 | sort -u \
  | grep -Ev "^($script_tests)$" || true)
[ -n "$bridge_binaries" ] || { echo "run-mutation.sh: no test binaries found in $bridge_build" >&2; exit 1; }
rm -f "$out/mull-bridge.sqlite"
(
  cd mutation/bridge || exit 2
  for binary in $bridge_binaries; do
    path=$(find "$bridge_build" -name "$binary" -type f -executable | head -1)
    if [ -z "$path" ]; then
      echo "run-mutation.sh: binary not built: $binary, skipping" >&2
      continue
    fi
    # A warmup or baseline run past Mull's 3 s default timeout aborts the
    # whole stage before any mutant runs; test_session holds hundreds of
    # gtest cases and needs longer under instrumentation, so the bridge
    # runs carry a 60 s timeout while core and cpp keep the default.
    mull-runner --allow-surviving --timeout 60000 --reporters SQLite --report-dir "$out" --report-name mull-bridge "$path" \
      >"$out/mull-bridge-$binary.log" 2>&1 || { tail -20 "$out/mull-bridge-$binary.log"; exit 1; }
  done
  mull-reporter --allow-surviving --reporters Elements --report-dir "$out" --report-name mull-bridge \
    "$out/mull-bridge.sqlite" \
    >"$out/mull-bridge-reporter.log" 2>&1 || { tail -20 "$out/mull-bridge-reporter.log"; exit 1; }
) || exit 1
python3 - "$out" <<'EOF'
import glob
import json
import os
import sys

out = sys.argv[1]
candidates = sorted(glob.glob(os.path.join(out, "mull-bridge*.json")))
if not candidates:
    sys.exit("run-mutation.sh: mull-reporter wrote no bridge Elements report")
elements = json.load(open(candidates[0]))
surviving = {"Survived", "Timeout", "NoCoverage", "RuntimeError"}
mutants = []
for path, data in elements.get("files", {}).items():
    for mutant in data.get("mutants", []):
        status = mutant.get("status")
        if status == "Ignored":
            continue
        if status == "Killed":
            outcome = "killed"
        elif status in surviving:
            outcome = "survived"
        else:
            sys.exit(f"run-mutation.sh: unknown Mull status: {status}")
        line = mutant["location"]["start"]["line"]
        mutator = mutant.get("mutatorName", "unknown")
        mutants.append(
            {
                "id": f"bridge:{path}:{line}:{mutator}",
                "file": path,
                "line": line,
                "mutator": mutator,
                "outcome": outcome,
            }
        )
json.dump({"component": "bridge", "mutants": mutants}, open(os.path.join(out, "bridge.json"), "w"), indent=2)
print(f"mull-bridge: {len(mutants)} mutants from {candidates[0]}")
EOF
record_timing bridge $((SECONDS - bridge_start))
fi

if wants cpp; then
# The C++ layer, from mutation/cpp: Mull runs one binary per Unity test
# group, the same shape as the bridge loop. The run happens with
# mutation/cpp as the working directory, so its own mull.yml (which keeps
# the core sources, the test support and the system headers out of the
# score) applies instead of the root one.
cpp_start=$SECONDS
cpp_build="$out/cpp-build"
cmake -S mutation/cpp -B "$cpp_build" -G Ninja -DCMAKE_C_COMPILER=clang-18 -DCMAKE_CXX_COMPILER=clang++-18 \
  -DCMAKE_C_FLAGS="$plugin" -DCMAKE_CXX_FLAGS="$plugin" \
  >"$out/cpp-configure.log" 2>&1 || { cat "$out/cpp-configure.log"; exit 1; }
cmake --build "$cpp_build" >"$out/cpp-build.log" 2>&1 || { tail -20 "$out/cpp-build.log"; exit 1; }
cpp_binaries=$(ctest --test-dir "$cpp_build" -N 2>/dev/null | sed -n 's/^ *Test *#*[0-9][0-9]*: //p' | cut -d. -f1 | sort -u \
  | grep -Ev "^($script_tests)$" || true)
[ -n "$cpp_binaries" ] || { echo "run-mutation.sh: no test binaries found in $cpp_build" >&2; exit 1; }
rm -f "$out/mull-cpp.sqlite"
(
  cd mutation/cpp || exit 2
  for binary in $cpp_binaries; do
    path=$(find "$cpp_build" -name "$binary" -type f -executable | head -1)
    if [ -z "$path" ]; then
      echo "run-mutation.sh: binary not built: $binary, skipping" >&2
      continue
    fi
    mull-runner --allow-surviving --reporters SQLite --report-dir "$out" --report-name mull-cpp "$path" \
      >"$out/mull-cpp-$binary.log" 2>&1 || { tail -20 "$out/mull-cpp-$binary.log"; exit 1; }
  done
  mull-reporter --allow-surviving --reporters Elements --report-dir "$out" --report-name mull-cpp \
    "$out/mull-cpp.sqlite" \
    >"$out/mull-cpp-reporter.log" 2>&1 || { tail -20 "$out/mull-cpp-reporter.log"; exit 1; }
) || exit 1
python3 - "$out" <<'EOF'
import glob
import json
import os
import sys

out = sys.argv[1]
candidates = sorted(glob.glob(os.path.join(out, "mull-cpp*.json")))
if not candidates:
    sys.exit("run-mutation.sh: mull-reporter wrote no cpp Elements report")
elements = json.load(open(candidates[0]))
surviving = {"Survived", "Timeout", "NoCoverage", "RuntimeError"}
mutants = []
for path, data in elements.get("files", {}).items():
    for mutant in data.get("mutants", {}):
        status = mutant.get("status")
        if status == "Ignored":
            continue
        if status == "Killed":
            outcome = "killed"
        elif status in surviving:
            outcome = "survived"
        else:
            sys.exit(f"run-mutation.sh: unknown Mull status: {status}")
        line = mutant["location"]["start"]["line"]
        mutator = mutant.get("mutatorName", "unknown")
        mutants.append(
            {
                "id": f"cpp:{path}:{line}:{mutator}",
                "file": path,
                "line": line,
                "mutator": mutator,
                "outcome": outcome,
            }
        )
json.dump({"component": "cpp", "mutants": mutants}, open(os.path.join(out, "cpp.json"), "w"), indent=2)
print(f"mull-cpp: {len(mutants)} mutants from {candidates[0]}")
EOF
record_timing cpp $((SECONDS - cpp_start))
fi

if wants gen; then
# The generator: mutmut runs the gen suite once per mutant, from a workspace
# shaped the way its path-to-key mapping needs. Only the surviving and
# otherwise undecided mutants need locating: the first hunk of the diff that
# mutmut show prints names the line. The report asks mutmut for that diff in
# its own process, because one process per survivor took minutes of the leg.
gen_start=$SECONDS
host_dir="$out/host-lib"
bash scripts/build-host-lib.sh "$host_dir" >"$out/host-build.log" 2>&1 || { tail -20 "$out/host-build.log"; exit 1; }
export R2S_HOST_LIB_DIR="$host_dir"
# The workspace sits outside the checkout: pytest walks up from mutants/ and
# loads every conftest it finds, so one staged inside the tree would load the
# repository's own conftest beside the copy and register its options twice.
work=$(mktemp -d "${TMPDIR:-/tmp}/r2s-mutmut-XXXXXX") || exit 2
# A failing step exits from inside the subshell, so the cleanup needs to run
# on every exit path rather than after the last command.
trap 'rm -rf "$work"' EXIT
bash scripts/stage-mutmut-workspace.sh "$root" "$work" >"$out/mutmut-stage.log" 2>&1 || {
  cat "$out/mutmut-stage.log"
  exit 1
}
(
  cd "$work" || exit 2
  mutmut run "${gen_mutants[@]}" >"$out/mutmut-run.log" 2>&1 || { tail -20 "$out/mutmut-run.log"; exit 1; }
  mutmut export-cicd-stats >"$out/mutmut-stats.log" 2>&1 || { tail -5 "$out/mutmut-stats.log"; exit 1; }
  cp mutants/mutmut-cicd-stats.json "$out/mutmut-cicd-stats.json" || exit 1
  # --all takes a value in mutmut 3.8.1, so a bare --all exits 2.
  mutmut results --all true >"$out/mutmut-results.log" 2>&1 || { tail -5 "$out/mutmut-results.log"; exit 1; }
  python3 - "$out" "$gen_part" "$gen_parts" <<'EOF'
import json
import os
import re
import sys

from mutmut.stats import status_by_exit_code
from mutmut.mutation.data import SourceFileMutationData
from mutmut.mutation.diff_apply import get_diff_for_mutant
from mutmut.utils.file_utils import walk_mutatable_files

out, part, parts = sys.argv[1:4]
mutants = []
for path in walk_mutatable_files():
    data = SourceFileMutationData(path=path)
    data.load()
    # The run happens in the staged workspace, where the package sits at the
    # top; every report and triage entry names the path in the checkout.
    repo_path = str(path)
    if repo_path.startswith("r2s_gen/"):
        repo_path = f"gen/{repo_path}"
    for key, code in data.exit_code_by_key.items():
        status = status_by_exit_code[code]
        if status in ("killed", "skipped", "not checked"):
            outcome = "killed" if status == "killed" else None
            if outcome is None:
                continue
            line, mutator = 0, key
        elif status in ("survived", "timeout", "no tests", "suspicious", "segfault"):
            outcome = "survived"
            try:
                shown = get_diff_for_mutant(key, path=path)
            except Exception as error:
                sys.exit(f"run-mutation.sh: mutmut has no diff for {key}: {error!r}")
            hunks = re.findall(r"^@@ -\d+(?:,\d+)? \+(\d+)", shown, re.M)
            line = int(hunks[0]) if hunks else 0
            mutator = key
        else:
            sys.exit(f"run-mutation.sh: unknown mutmut status: {status} for {key}")
        mutants.append(
            {
                "id": f"gen:{repo_path}:{line}:{mutator}",
                "file": repo_path,
                "line": line,
                "mutator": mutator,
                "outcome": outcome,
            }
        )
result = {"component": "gen", "mutants": mutants}
if part:
    result.update(part=int(part), parts=int(parts))
json.dump(result, open(os.path.join(out, "mutmut.json"), "w"), indent=2)
print(f"mutmut: {len(mutants)} mutants")
EOF
) || exit 1
record_timing "gen${gen_part:+-$gen_part}" $((SECONDS - gen_start))
fi

# A single suite leaves its normalized result and wall time behind for the
# report job to merge; only a full run triages and gates here.
if [ "$suite" != all ]; then
  case "$suite" in
    core) result="$out/mull.json" ;;
    bridge) result="$out/bridge.json" ;;
    cpp) result="$out/cpp.json" ;;
    gen|gen-[123]) result="$out/mutmut.json" ;;
  esac
  [ -f "$result" ] || { echo "run-mutation.sh: result missing: $result" >&2; exit 1; }
  seconds=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1])).get(sys.argv[2], "?"))' \
    "$out/timings.json" "$suite")
  echo "suite: $suite measured in ${seconds}s: $result"
  exit 0
fi
for name in mull bridge cpp mutmut; do
  [ -f "$out/$name.json" ] || { echo "run-mutation.sh: result missing: $out/$name.json" >&2; exit 1; }
done
[ -f "$out/timings.json" ] || { echo "run-mutation.sh: timings missing: $out/timings.json" >&2; exit 1; }
python3 scripts/mutation_triage.py --mull "$out/mull.json" --mutmut "$out/mutmut.json" \
  --bridge "$out/bridge.json" --cpp "$out/cpp.json" \
  --equivalent mutation/equivalent.yaml --timings "$out/timings.json" --out "$out/report.md" --gate
status=$?
echo "report: $out/report.md"
exit $status

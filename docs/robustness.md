# Robustness numbers

How the nightly mutation and fuzz runs turn into published, gated numbers.
The size and stack side lives on the [budgets](budgets.md) page; this page
covers the test-quality side. The mutation score and the seed-corpus
coverage report run nightly only: no pull request check and no release gate
runs them, so those numbers never block a change. The seed replay itself
runs on every pull request.

## Mutation scores

Mull mutates the core C code and runs the core unit binaries; mutmut
mutates the generator and runs the generator suite; Mull also mutates
the bridge's ROS-free classes and runs their harness binaries, and the
C++ layer sources with theirs. Each run
normalizes its tool output and `scripts/mutation_triage.py` scores every
area:

| area | floor | measured by |
| --- | --- | --- |
| core | 85% | Mull over the core unit binaries |
| cpp | 75% | Mull over the harness in `mutation/cpp` |
| gen | 80% | mutmut over the generator suite |
| bridge | 70% | Mull over the harness in `mutation/bridge` |

The floors repeat `tools/robustness.yaml`, which is the single source the
triage script reads; `scripts/test_robustness.py` fails when this page or
the script drifts from that file. The core and bridge floors returned to 85% and 70% with #926, which
triaged the 2026-12-06 survivors. The bridge harness compiles the scheduler,
the time sync, the framing, the core port slot, the verdict cache and the
session with their gtest binaries, all without
ROS, so the existing mutation image measures them with no ROS install.
The rclcpp shell around those classes has no harness yet and stays out
of the score; the core framing sources the harness links stay out too,
since the core row owns them. The session's converter arrives as a stub
without the ROS introspection libraries, and the one field-path test that
needs them stays in the bridge suite. The C++ layer harness compiles the runtime,
action and service sources over the core with their Unity binaries, and
the core sources and the test support stay out of its score the same way.

The suites run as matrix legs, because together they outgrew a single two
hour budget: core, bridge and cpp take one leg each, and the generator
takes three. Each leg measures its own suite, or its part of the
generator, under its own ceiling, sized from its measured seconds with at
least 30 minutes of margin, and uploads its normalized result with the
wall seconds it took. A generator leg is meant to stay under half of its
ceiling, because the time of the same work varies widely between runners.
The merge job combines the legs into one triage report, and the score
table shows the seconds of each leg beside its suite's score, so the
margin inside each ceiling stays visible.

The generator legs deal the mutants by the last digit of the number
mutmut gives each one, so every mutant runs in exactly one leg and a new
source file needs no list to join. Every leg still runs the whole
generator suite once, to learn which tests cover which function. The
merge scores the parts as one component against the one floor. When a leg
left no result, the generator reads `incomplete` with the number of parts
measured, and the gate does not judge it: the leg that failed or ran out
of time already turned the run red.

A measured score below its floor fails the merge job after the report
is written, and the scheduled failure reporter files the regression.
A leg the timeout cancels files its ticket the same way: the reporter
selects cancelled jobs beside failed ones. Unmeasured areas never fail
the gate. The report lands as the `mutation-report` artifact plus the
job summary, which is also where the trend lives: past nightly runs keep
their reports, and the summary shows the current scores against the
floors above.

`scripts/run-mutation.sh` settles its report directory before it starts:
Mull writes its reports only after the last mutant, so a directory that
cannot hold them is refused in the first second instead of failing the
run minutes later. Every report path it passes to Mull names the
directory and a bare report name apart, because Mull joins the two
itself and an absolute name would land the report under the invocation's
working directory.

The generator stage runs in a workspace `scripts/stage-mutmut-workspace.sh`
builds, because mutmut's rules fix its shape. mutmut names a mutant after
the source path it is given, so the package sits at the top of that
directory for its keys to match the name the tests import, and the rest of
the tree sits beside it for the tools that read their own path upward (the
arduino library builder looks for the firmware assets that way). mutmut
runs pytest from `mutants/`, so the suite and every tree the tests resolve
through the repository root are staged there too. The workspace lives
outside the checkout, and its copied tree carries one `conftest.py`: pytest
loads the conftest of every directory above its rootdir, so a workspace
inside the checkout, or a second copy at its top, registers the repository
root's options twice. The tests that install the package in a subprocess
(`test_packaging.py`, `test_rosidl_plugin.py`) are ignored: mutmut rewrites
the sources to import its trampoline, and a pip or colcon subprocess has no
mutmut to import.

## Equivalent mutants

A surviving mutant is either a missing test or a mutant no test could
kill. The maintainers record the second kind in
`mutation/equivalent.yaml`, one entry per mutant with the reason it is
equivalent. Anything missing from that file lands in the report's triage
list. An entry that names no surviving mutant is reported as stale, so
the list cannot rot silently.

## Fuzz coverage

Each libFuzzer target replays its committed seeds under gcov
(`R2S_FUZZ_COVERAGE=1`), and `tools/fuzz_coverage.py` renders which lines
each target's seeds reach:

| target | code its seeds reach |
| --- | --- |
| framer | the framer, rCOBS and the CRC |
| rcobs_decode | the rCOBS decoder |
| session | the session and everything it decodes through |
| codec | the codec interpreter and its helpers |

The exact file list per target lives in `tools/robustness.yaml`.
The coverage report is published as the `fuzz-coverage` artifact plus the
job summary, and it never gates: a low percentage informs, only a broken
measurement fails the run. The seeds themselves come from the conformance
vectors (`tools/fuzz_corpus.py` generates them; `make vectors` refreshes
them), plus hand-written edge cases beside them.

## Regression inputs

A timed fuzz run keeps whatever libFuzzer adds beyond the copied seeds
under `R2S_FUZZ_ARTIFACTS_DIR`: crashers, timeouts, OOM and leak inputs
under `crashers/<target>`, new coverage-increasing inputs under
`new-inputs/<target>`. The nightly uploads them as the `fuzz-crashers`
and `fuzz-new-inputs` artifacts. A finding becomes a permanent seed by
hand:

```sh
cp fuzz-artifacts/crashers/framer/crash-deadbeef core/fuzz/corpus/framer/regression_deadbeef
R2S_FUZZ_SECONDS=0 make test FUZZ=1
```

Every run prints its seed as `-- fuzz: seed <n>`, and `R2S_FUZZ_SEED=<n>`
replays it; the PR smoke fuzzes from a fixed seed, the nightly from a
fresh one.

Anything named `regression_*` is kept as committed: the corpus check only
polices the generated `vector_*`, `step_*` and `transcript_*` names, and
the 60-second smoke run on every pull request replays the new seed from
then on.

## How to reproduce

Run the nightly jobs on demand with `workflow_dispatch` on the nightly
workflow, or locally in the dev image. The mutation run needs its own
image (`docker/mutation/Dockerfile`); the fuzz side runs in the dev image
itself. `R2S_MUTATION_SUITE` with one of `core`, `bridge` or `cpp`
measures a single suite the way its matrix leg does, `gen` measures the
whole generator, and `gen-1` to `gen-3` measure the part of it one leg
does; the default measures all four suites and gates:

```sh
R2S_FUZZ_SECONDS=0 R2S_FUZZ_COVERAGE=1 R2S_FUZZ_ARTIFACTS_DIR=fuzz-artifacts bash scripts/fuzz.sh
```

The coverage summary prints per target, and the full report lands in
`fuzz-artifacts/coverage/fuzz-coverage.md`. The bridge harness configures
and runs on its own in the mutation image, which carries gtest and yaml-cpp,
which is how its binaries are checked outside the nightly (the image adds
the Mull flags):

```sh
cmake -S mutation/bridge -B /tmp/bridge-harness -G Ninja
cmake --build /tmp/bridge-harness
ctest --test-dir /tmp/bridge-harness
```

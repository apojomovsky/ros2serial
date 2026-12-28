# ros2serial testing

Oct 20, 2026 · @Alexis Pojomovsky · part of the design series after `docs/00-design.md`

> **What this is.** The testing strategy: the principles, how code must be written so it can be tested, what is tested at which level, when each test runs, how much is enough, and how the tests themselves are kept honest. It is normative: a ticket that adds code follows it, and a reviewer rejects code that breaks it. `docs/00-design.md` Part II summarizes it and links here.

## Testing in practice

Start here when something fails. The sections below stay normative; this one maps them to commands. For where each part lives in the tree and how a message travels through the running system, see `docs/02-architecture.md`.

### Test levels

Each level with the tree it lives in and the target that runs it:

```mermaid
flowchart TB
    unit["Unit, component and bridge<br/>core/tests, gen/tests, bridge tests with fakes<br/>make test-core, test-gen, test-bridge, test-cpp"]
    contract["Contract and golden<br/>spec/vectors, gen/tests snapshots<br/>same scopes as unit"]
    posix["Integration<br/>tests/e2e with ports/posix over a pty<br/>make e2e-posix"]
    avr["System<br/>tests/e2e with tests/harness in simavr<br/>make e2e-avr"]
    fuzz["Fuzz<br/>core/fuzz corpus<br/>FUZZ scope"]

    unit --> contract --> posix --> avr
    unit --> fuzz
```

### CI flow

What each job's package installs cost per run is measured on the [per-job
install cost](benchmarks/ci-per-job-install-cost.md) page; it is the record
behind the decision to keep one image instead of derived ones.

The `plan` job maps a pull request's changed files to the jobs those files can affect (`tools/ci_jobs.py`), and each section job gates on its own output. The map reads the Taskfile's `sources:` lists, so it and what each section reads cannot disagree; a change to a tree every job builds in, a workflow or the suite plumbing, and a path no section reads, all select the full matrix. Pushes to `master` and manual runs select every job. A matrix job gates its steps rather than the job, because a job-level skip never expands the matrix and GitHub then reports the bare job name, leaving the required expanded names such as `bridge (jazzy)` or `scripts (0)` expected forever; the gate is written once in the job's `R2S_SELECTED` value and read by every step. The SCRIPTS scope runs as one job per shard; the `e2e-isolation` job runs the two e2e sections side by side when the map selects the `nightly` output, and the `nightly` job calls the shared nightly jobs on pull requests carrying the `fuzz-long` label, so the long fuzzing runs on pull requests only with that label. A version tag runs the same nightly jobs with the long fuzzing off, and they gate the publish.

```mermaid
flowchart TB
    diff["changed files"]
    plan["plan: one job per changed file set; an unknown path runs everything"]
    subgraph jobs["Section jobs, each running only when its scope is selected"]
        lint["lint"]
        shards["scripts, one job per shard"]
        backends["core, gen, bridge, cpp"]
        e2e["e2e-posix matrix, e2e-avr, e2e-isolation"]
        gates["coverage, docs, readme, examples, budgets, fuzz-smoke"]
        cinight["nightly: nightly-jobs.yml when labelled fuzz-long; fuzz-long only with that label"]
    end
    full["Master or manual: every job runs"]
    shared["nightly-jobs.yml: fuzz-long, soak, mutation, big-endian"]
    sched["nightly.yml on schedule"]
    rel["release.yml on a version tag: nightly jobs with fuzz off gate the publish; only plain tags publish, each marked Latest"]

    diff --> plan --> jobs
    full --> jobs
    cinight --> shared
    sched --> shared
    rel --> shared
```

### Rerunning one failure

`make check` runs the stale tasks for the current tree and prints which scopes it chose. A fresh tree runs the full suite once, then stays incremental; `R2S_FULL=1` forces all the tasks. From there, narrow down:

- One scope: `make test-core`, `test-gen`, `test-bridge`, `test-cpp`, `test-scripts`, `make e2e-posix`, `make e2e-avr`. `make test-all` runs the whole suite unscoped.
- One pytest file or node: `make pytest ARGS='<path>[::name] [-k expr]'`.
- One core unit test: `make ctest ARGS='<regex>'`, which builds the gcc config only and keeps the random order.
- A misspelled scope variable fails with the list of valid scopes instead of running the wrong set.

### Flakes

The likely flakes live at the upper levels, where timing is real. The time sync scenario judges stamps within a bound, and the shared CI host needs headroom above the default (the CI e2e jobs set a wider bound, and the isolation pairs skip that scenario). simavr runs at its own pace, so wall-clock sleeps never appear in tests. A timing-sensitive e2e scenario that passes locally and fails on CI is the classic signature.

One retry policy covers every end-to-end run, local or CI: a failed scenario reruns once, inside run.sh and run-avr.sh. A recovery warns with e2e-flake and appends the scenario tag to the flakes.txt artifact, so the first-attempt failure is counted and visible. No workflow loops over a whole suite and no job reruns: a scenario that fails both attempts fails the run, and that second failure is a real bug to file as an issue. Unit and component tests never retry: a failure there is deterministic and fixed at the root cause, never quarantined or loosened.

## 1. Principles

1. **Tests are the specification's executable form.** The spec says what must happen on the wire; the vectors and tests prove each implementation does it. A behavior without a test is not guaranteed.
2. **Test behavior, not implementation.** Tests go through a module's public interface and check observable results: bytes out, return codes, counters, callbacks, published ROS messages. Refactoring a module's internals never requires changing its tests.
3. **One source of truth per fact.** Wire behavior lives in `spec/vectors/`, and every implementation reads the same files. No test hard-codes an expected frame that a vector already defines.
4. **Fast, deterministic, hermetic.** A test gives the same result on every run, on every machine, in any order, without network access or wall-clock time. A test that can't meet this moves to a level where it can be isolated (nightly, hardware), never into the PR suite as a flaky test.
5. **Push tests down.** Each fact is tested at the lowest level that can observe it. End-to-end tests prove that the parts are wired together and that the system meets its user-visible goals; they do not re-test framing edge cases.
6. **Every failure is a test.** A bug is fixed by first adding the test, vector or corpus entry that reproduces it.
7. **Measure the tests, not just the code.** Coverage says what ran; mutation testing says what was actually checked. Both are tracked.
8. **Testability is a design constraint.** Code that is hard to test is redesigned, not left untested.

## 2. Designing for testability

These rules shape how the code is written. They are part of the code review, not optional advice.

### 2.1 MCU core (C99)

- **All mutable state lives in one struct per module, as a single static instance.** The public API stays handle-free (one node per firmware), and internal functions access the instance directly, so small targets pay nothing for testability. The framer also offers caller-owned instances for hosts that frame several links; the singleton stays the default instance. Host test builds compile with `R2S_TESTING`, which adds `r2s_test_reset()` to zero every instance; every test starts from it. No other code differs between test and target builds.
- **Seams are link-time.** The only boundaries to the outside are the port functions (`r2s_port_*`) and the user handlers (`r2s_on_*`). Tests link a fake port (`core/tests/support/fake_port.c`) instead of a real one. No function pointers are needed, so the zone rules and testability never conflict.
- **The fake port is scriptable.** It queues RX bytes, captures every TX byte, sets the tick, sets `tx_free`, and records handler calls. Assertions are made on captured bytes decoded with the same vector helpers the conformance tests use.
- **Time is an input.** The core reads time only through `r2s_port_tick()`. Nothing in the core waits, sleeps or busy-loops. Tests advance the fake clock explicitly, including across the 32-bit wraparound.
- **Algorithms are pure functions.** CRC, rCOBS, varint, the codec interpreter and the time arithmetic take inputs and return outputs, with no hidden state. They are tested directly from vectors and properties.
- **The session is a state machine with explicit events.** Frame received, tick advanced and publish requested are the only inputs; frames sent, state changes and counters are the only outputs. This is what makes model-based testing (section 5.4) possible.
- **Every error path is reachable from a test.** Each `R2S_ERR_*` code and each counter has a way to be triggered through the fake port. Code that cannot be reached that way is dead code and is removed.
- **Compile-time features are tested as builds.** Each `R2S_WITH_*` switch changes what is compiled, so the core unit suite also builds configurations without logging or time, services-only, a two-level-deeper nesting table and the smallest receive ring.
- **The host build is the same code.** The arch macros (`R2S_FLASH`, `R2S_FLASH_READ_BYTE`) have host definitions, and nothing else changes. What only the target can show (flash placement, timing, stack) is tested in simavr.
- **A host shared library for model-based tests.** `libr2s_host` is the core plus the fake port, built with `R2S_TESTING` and exposing the fake port's controls, so Python tests can drive the real C code through `ctypes`.

### 2.2 C++ layer

- Header-only templates are instantiated in test translation units for every message type the tests use, on the host and with avr-g++.
- The runtime registration path keeps its RAM table behind the same three accessors as the static path, so the core's tests cover both backends with the same scenarios.

### 2.3 Generator (Python)

- **Functional core, thin shell.** The pipeline is parse, resolve, model, emit, with every stage a pure function from data to data (emitted files are strings). File and environment access stays in `cli.py`.
- **Errors are values until the edge.** Each stage returns precise error objects (file, key path, message, fix); the CLI formats them. Error messages are tested as data, plus one golden test per message.
- **Deterministic output.** No timestamps, no dictionary-order dependence, no absolute paths in generated files.

### 2.4 Bridge (C++)

- **The ROS node is a shell.** The session state machine, the time estimator, the rate limiter and scheduler, and the packed-to-CDR converter are plain C++ classes with no rclcpp dependency, except the converter's use of type support. `r2s_bridge::Bridge` wires them to rclcpp.
- **Interfaces at the edges:** a `Transport` (real termios, fake in tests) and a `Clock` (steady clock in production, a manual clock in tests). Nothing reads time or the serial port directly.
- **Fakes over mocks.** Tests use the fake transport and the manual clock and assert on what was sent and published. gmock is allowed only where no fake can observe the behavior.

## 3. What to test

| Test | Don't test |
| --- | --- |
| Every normative statement of the spec, through vectors | Private helpers directly (test them through their module) |
| Every public function's contract, including each error code | The compiler, the C library, rclcpp or pyserial themselves |
| Boundaries: empty, one, maximum, maximum plus one, wraparound | Trivial accessors with no logic |
| Every state machine transition and every timeout | Exact log wording, beyond the fields the spec defines (level, logger, topic, field) |
| Every counter, by triggering it | Generated code line by line (golden files and behavior cover it) |
| Invariants as properties (round trips, no zero bytes in rCOBS output, zero CRC residue, monotonic time) | Implementation choices the spec leaves open |
| Resource budgets: flash, RAM, stack, cycles per byte | |
| Every bug ever fixed | |

**Spec traceability.** Every normative statement in `spec/protocol.md` is a list item starting with its ID (for example `[FRM-4]`, `[SES-7]`, `[TIM-2]`). Vectors and tests name the IDs they cover, and `tools/spec_coverage.py` fails CI when an ID has no test or a test names an unknown ID. This turns "is the spec tested" into a checked fact. A test names IDs on a marker line of its own, `covers: FRM-4, FRM-5`, as a comment or in a docstring. A rule specified before its implementation lands is listed in `tools/spec_pending.txt` with the ticket that will cover it. A rule in a section whose heading ends in `(local)` never appears on the wire, so a test covers it and the takeoff ritual does not pair it with a vector. The check fails once a listed rule is covered, rejects tickets that are not in the design, and on a PR accepts new entries only for rules the PR itself adds to the spec, so a rule that was ever required can never be parked there.

## 4. Test levels

From the bottom of the pyramid up. Most tests live at the first three levels; the upper levels have few, carefully chosen tests.

| Level | Scope | Doubles | Examples | Tooling |
| --- | --- | --- | --- | --- |
| **Unit** | One function or module | None, or the fake port | CRC, rCOBS, varint, codec, time math; config validation; estimator math | Unity (C), pytest (Python), gtest (C++) |
| **Component** | One subsystem through its public API | Fake port, fake transport, manual clock | Core session handshake and reset rules; bridge session with a fake transport; generator end to end on example configs | Same |
| **Contract** | Every implementation against the shared vectors | None | C core, Python reference and bridge framing and conversion on `spec/vectors/` | Generated runners per language |
| **Integration** | Real components together, simulated MCU | The posix virtual MCU over a pty | Bridge plus posix MCU: handshake, pub, sub, log, time, remapping, reconnect | launch_testing |
| **System** | Real firmware, simulated hardware | simavr | The key scenarios (section 10) on simavr | simavr harness |

Alongside the levels, these test kinds apply where they fit:

| Kind | Where | Purpose |
| --- | --- | --- |
| Property-based | Codec, rCOBS, varint, CRC, time math, generator | Find inputs nobody thought of; check invariants |
| Model-based | Core session against a Python model of the state machine | Check long random event sequences, including timeouts and resets |
| Differential | C core vs Python reference vs bridge, on random messages | Catch disagreement between implementations |
| Fuzzing | Every byte parser: rCOBS decoder, framer, codec, session input | No crash, hang or out-of-bounds access on any input |
| Fault injection | Bridge and MCU through a corrupting pty proxy | Recovery and counters under corruption, loss and duplication |
| Golden | Generator outputs, error messages | Make every output change visible in review |
| Static analysis | All C, C++, Python, workflows, shell | cppcheck, ruff, uncrustify, actionlint, zizmor, shellcheck; the zone check on the core. ruff caps function size everywhere (C901, PLR0915): a function that already broke the caps carries `# noqa: C901, PLR0915` on its def line, `scripts/test_complexity_gate.py` fails when one stops needing it (delete it) and a new violation is fixed, not added to the list |
| Sanitizers | Host builds of core, C++ layer and bridge | ASan and UBSan on every PR; the bridge in the jazzy leg |
| Budget and performance | Firmware builds, simavr | Flash, RAM, stack, cycles per byte, latency at given rates |
| Soak | Integration and system levels | Hours of traffic without leaks, counter drift or lost sync |
| Compatibility | Whole stack | Distro and RMW matrix, compilers, Arduino core versions, big-endian |
| Documentation | Examples, README and docs snippets | Every code snippet compiles; every example builds; every walkthrough page runs its own blocks |

## 5. How to test

### 5.1 Writing tests

- **One behavior per test**, named for it: `test_<unit>_<condition>_<expected>` (C and Python), `TEST(Unit, ConditionExpected)` (gtest). The name reads as a sentence in the failure report.
- **Arrange, act, assert**, visibly separated. No logic in tests beyond iterating over vectors or cases; a test that needs an `if` is two tests.
- **Failure messages explain themselves:** expected and actual bytes in hex, the vector name, the spec ID.
- **No sleeps.** Time advances through the fake clock or the manual clock. At the integration and system levels, waits poll a condition with a timeout; they never sleep a fixed duration.
- **Independence.** Every test resets state (`r2s_test_reset()`, fresh fixtures) and passes in any order and alone. Test suites run in random order on every PR.
- **Test code is code.** Same formatting, linting and review standards; shared helpers live beside the tests they serve (`core/tests/support/`, `tests/e2e/e2e_support/`, `bridge/r2s_bridge/test/support/`), never copied.

### 5.2 Randomness

- Property-based and fuzz tests use a fixed seed on PRs and a fresh seed nightly. Every random test prints its seed, and a failure is reproducible from the seed alone.
- Test order is random too, under one seed. The core shuffles through `ctest --schedule-random`, the bridge gtests through `GTEST_SHUFFLE=1` with `GTEST_RANDOM_SEED`, and every pytest suite shuffles its collected items in conftest.py. Each run prints its seed, and one seed replays the gtest-case order inside each binary and the pytest-item order (ctest picks the binary order itself, outside the seed):

```console
R2S_TEST_SEED=<n> make test GEN=1
R2S_TEST_SEED=<n> make test BRIDGE=1
R2S_TEST_SEED=<n> make test-scripts
```
- Every input that ever failed is added permanently: to the hypothesis example database, the fuzz corpus or a vector file.
- A fuzz failure replays from its seed alone. The log prints the seed as `-- fuzz: seed <n>`, and rerunning with that seed repeats the run, for one target or for all of them:

```console
R2S_FUZZ_SEED=<n> TARGET=<target> make fuzz
```

Crash, timeout and OOM inputs survive a red run under `crashers/<target>` in `R2S_FUZZ_ARTIFACTS_DIR`: the PR smoke uploads them as `fuzz-smoke-crashers`, the nightly as `fuzz-crashers`, so a rerun starts from the seed and the kept input. The nightly additionally keeps every target's new inputs in a per-target cache and folds it back in with `-merge=1`, so each night starts where the last one left off instead of restarting from the committed seeds.

### 5.3 Test doubles

- **Fakes first:** fake port, fake transport, manual clock, posix virtual MCU. They are small, have their own tests, and behave like the real thing within documented limits.
- **Never mock what you don't own.** rclcpp, type support and pyserial are exercised for real at the integration level, not mocked at the unit level.

### 5.4 Model-based testing of the session

A Python model of the MCU session (states, timers, counters) lives next to the reference codec. A hypothesis state machine generates random event sequences (frames from the host, valid and corrupted, tick advances, publishes, resets) and applies each to the model and to the real C core through `libr2s_host`. After every step, the frames sent, the state and the counters must match. The bridge's session is checked against the same transcripts by scripted gtest, not by a model.

### 5.5 Vectors

```yaml
# spec/vectors/messages/float32_1_5.yaml
name: float32_1_5
covers: [ENC-3]
type: std_msgs/msg/Float32
profile: {narrow_float64: false}
message: {data: 1.5}
payload: "00 00 c0 3f"
```

```yaml
# spec/vectors/rcobs/basic.yaml (delimiter included in "encoded")
covers: [COB-1, COB-2, COB-4, COB-7]
cases:
  - {decoded: "",            encoded: "01 00"}
  - {decoded: "00",          encoded: "01 01 00"}
  - {decoded: "00 00",       encoded: "01 01 01 00"}
  - {decoded: "11 22 00 33", encoded: "11 22 03 33 02 00"}
  - {decoded: "11 22 33 44", encoded: "11 22 33 44 05 00"}
  - {decoded: "11 00 00 00", encoded: "11 02 01 01 01 00"}
```

```yaml
# spec/vectors/rcobs/invalid.yaml: encodings a decoder must reject
covers: [COB-5, COB-6]
cases:
  - {encoded: "05 00",    reject: COB-5}
  - {encoded: "11 03 00", reject: COB-5}
```

A reject case gives only the encoding and the ID of the rule that rejects it, which must be one of the file's `covers`. Each reject vector breaks exactly one rule, so every correct decoder names the same one.

```yaml
# spec/vectors/messages/bool_reject.yaml: a payload a decoder must drop
name: bool_reject
covers: [ENC-6]
type: vec_msgs/msg/Flag
profile: {narrow_float64: false}
definitions:
  vec_msgs/msg/Flag: |
    bool flag
payload: "02"
rejects: ENC-6
```

A reject message vector carries no `message`: its payload breaks the rule its `rejects` names, which must be one of the file's `covers`. The C check expects the matching codec status (`R2S_ERR_BOUNDS` for ENC-16, `R2S_ERR_DECODE` otherwise), the Python reference expects the matching `Rejected` rule, and the bridge converter expects the matching `ConvertFail`. The one exception is ENC-16: the host holds no bounds, so the reference still decodes the payload, and the check passes when the payload's count exceeds the inline bound.

A vector whose type no snapshot holds defines it inline under `definitions`, mapping each custom type name to its .msg text. The Python reference resolves the same definitions, and the C runner builds its descriptor tables from them through r2s-gen, so custom types run the same decode and round-trip check as bundled ones.

```yaml
# spec/vectors/frames/float32_full.yaml
name: float32_full
covers: [ENC-3, FRM-4]
topic_id: 16
seq: 0
payload: "00 00 c0 3f"
frame: "10 00 00 00 c0 3f 1e 49"        # before rCOBS; CRC 0x491e stored little-endian
wire: "10 02 01 01 c0 3f 1e 49 05 00"
```

```yaml
# spec/vectors/varint/basic.yaml
covers: [VAR-1, VAR-2, VAR-4]
cases:
  - {value: 0,     encoded: "00"}
  - {value: 127,   encoded: "7f"}
  - {value: 128,   encoded: "80 01"}
  - {value: 300,   encoded: "ac 02"}
  - {value: 65535, encoded: "ff ff 03"}
```

- The first message vectors (Float32, Twist) are computed by hand and reviewed. The Python reference must reproduce them before it generates any further vector.
- A message vector writes a float value as a YAML number, or as `{bits: "<hex>"}`, the IEEE 754 bit pattern most significant bit first: 8 hex digits in a `float32` field, 16 in a `float64` one. Bits are the only way to write a NaN payload. A number in a `float32` field must be exactly representable in binary32, and one in a `float64` field is the binary64 value its decimal rounds to. YAML 1.1 reads a number without a decimal point or a signed exponent, such as `1e300`, as a string, so a number here carries both (`1.0e+300`). A narrow vector states binary64 values and its payload holds the binary32 that [ENC-11] makes; it never carries a NaN, because the rule says only that a NaN stays a NaN and IEEE 754 leaves its payload to the implementation, so a test asserts the predicate instead.
- Session vectors (handshake transcripts as ordered lists of host and MCU frames) and time vectors (tick, correction and expected `r2s_now()` results, including wraparound and maximum drift) are produced by the reference, reviewed by hand once, then frozen.
- Changing a frozen vector is a breaking wire change: it needs a protocol version decision recorded in the ticket.
- `tools/vectors_check.py` validates every file against its schema.
- The C message runner builds its descriptor tables from r2s-gen: the generated structs and tables are emitted into the runner itself, each record carries its type's index, and the check decodes the payload and encodes it back, or expects the rejecting status. No struct image is transcribed by hand, so every target decodes with its own sizes, offsets and byte order.
- `tools/spec_coverage.py` prints per-implementation decode coverage: each of VAR-2, VAR-3, VAR-4, ENC-6, ENC-14, ENC-16, ENC-17 and ENC-18 is proven by the C core, the Python reference and the bridge converter, through their own tests and through the shared vectors each consumes. The C and Python runners read the message and varint vectors; the bridge reads the message vectors and proves the varint rules through its own tests.

### 5.6 The core's host test harness

The core's host tests run on Unity, vendored unchanged at `core/tests/vendor/unity/` at a named tag. Updating it is a commit that copies the files from a newer tag and changes the version in its README. The rules below are what the harness does and why.

- **Generated runners, no hand-written mains.** `tools/unity_runner.py` writes each test executable's `main`: from the `test_*` definitions of a source file, or from the cases of vector files. Failures are reported against the test or check source, not against the generated file.
- **Vector checks chosen at link time.** A generated vector runner calls `r2s_vec_check_<kind>()` for each case and does not know which implementation it gets. The runner self-test links checks that compare each record's bytes with the vector's own text; each module's conformance test links its own check for the same files. The same mechanism serves both, with no function pointers in test code that might be copied into the core.
- **Fixtures are a separate tree.** `core/tests/fixtures/vectors/` holds files that exercise the runner, named `fixture_*`, and never counts as conformance or spec coverage.
- **Must-fail tests.** Tests under `core/tests/must_fail/` pass only when they fail with the expected message, which proves the assertion helpers and checks can fail at all.
- **One ctest entry per test function.** A generated runner runs one named test when given its name, and CMake registers each test function separately, so `ctest --schedule-random` runs every test alone, in a fresh process, in a random order. Vector runners stay one entry per kind: their checks hold no state.
- **Reset by convention.** A stateful core module keeps its state in one static struct and defines `r2s_<module>_test_reset()` under `R2S_TESTING`; `r2s_test_reset()` calls each, and Unity's `setUp` calls it after `fake_port_reset()` before every test, so a reset that anchors a timer reads the fresh tick.
- **The suite also runs at a near-wrap tick base.** `fake_port_reset()` installs `R2S_FAKE_TICK_BASE` when set, else the build's `FAKE_PORT_BASE_TICK`, and `scripts/core-test.sh` reruns the gcc host tests with a base 256 ticks below the 32-bit wrap, so a timer written as an absolute comparison fails there while the unsigned-difference timers stay green.
- **Configurations as builds.** One CMake project, configured once per CI configuration by `scripts/core-test.sh`: gcc and clang optimized, gcc `-m32`, clang with ASan and UBSan, and gcc with coverage held to the floors of section 6.
- **One pinned interpreter.** Every core configure passes `-DPython3_EXECUTABLE` with the path `scripts/r2s-python.sh` prints: `R2S_PYTHON_EXECUTABLE` when set, else the first `python3` on `PATH` that imports the project's modules. CMake would otherwise pick the newest interpreter it finds, so a newer user install without those modules would shadow the build. To build with another interpreter, export `R2S_PYTHON_EXECUTABLE` to its path; `make` forwards it into the dev image.

### 5.7 Oracles

| Oracle | Checks |
| --- | --- |
| Conformance vectors | C core, Python reference, bridge framing and conversion |
| Python reference codec and session model | A deliberately simple, readable implementation. It generates vectors and is the oracle for property-based, model-based and differential tests |
| Codec re-encode and bridge CDR round trip | Every input the codec and converter fuzz targets accept, byte for byte, with documented NaN exceptions |
| `rclpy.serialization.serialize_message` and rclcpp serialization | The bridge's packed-to-CDR output, byte for byte, per RMW |
| Installed type support hashes | The generator's RIHS01 hashes, per distro |
| Published check values | CRC-16/MCRF4XX of `"123456789"` is `0x6F91` |
| Hand computation | The first vectors, reviewed once |

## 6. How much is enough

Coverage is a floor that catches untested code; mutation score is the measure of how well the code is checked. Both are judged against the absolute floors below. On PRs the gate judges the lines the pull request changes: every added or modified measured line must be covered or carry a reasoned exclusion, even when the whole-package figure dips.

| Component | Line coverage | Branch coverage | Mutation score (nightly) |
| --- | --- | --- | --- |
| `core/` | 95% | 90% | 85% |
| `cpp/` | 90% | 85% | 75% |
| `gen/` (`r2s_gen`) | 95% | 90% | 80% |
| `bridge/` (excluding the rclcpp shell) | 90% | 80% | 70% |
| `scripts/`, `tools/` | 80% | | |

- **Spec coverage is 100%:** every spec ID has at least one test (`tools/spec_coverage.py`).
- **Error-path coverage is 100%:** every `R2S_ERROR_*` report code, every `R2S_ERR_*` status and every counter is triggered by at least one test.
- **Mutation testing** runs nightly with Mull (the core, the ROS-free bridge harness in `mutation/bridge` and the C++ layer harness in `mutation/cpp`) and mutmut (the generator), one suite per matrix leg, the generator over three, with a merge job; research ticket R13 confirms the tools. The published scores, floors and per-suite wall times are on the [robustness page](robustness.md). A measured score below its floor in `tools/robustness.yaml` fails the nightly once the triage report is written; areas the run does not measure yet read no data and never fail. Surviving mutants are triaged: either a test is added, or the mutant is recorded as equivalent with a one-line reason.
- Lines excluded from coverage carry an exclusion comment with a reason, and the exclusions are counted in the report. A changed line that is excluded without a reason fails the gate, naming the file and line.
- A changed line in a generated file, or in a file the package does not measure, is ignored and reported as ignored, never silently dropped.
- Branch coverage excludes compiler-generated exception edges: every gcovr measurement passes `--exclude-throw-branches`, so the arcs of calls that never throw in tests never enter the denominator.
- Core, bridge, gen and cpp are judged per changed line and against their floors; the `scripts/`/`tools/` floors are not gated yet. The base is still measured with the same command and reported next to the head figure, so the comparison stays honest.
- A base that no longer measures does not block the pull request that repairs it. The gate reports the base as unmeasured, skips the delta checks, and judges the head by its floors and its changed lines alone, passing only when the head is green. The log and the job summary name the base commit and the failing suite. A red head still fails, and so does a head below its floors or with uncovered changed lines.
- The floors start at these values from the first ticket of each component, rather than being raised later: tests are written first, so there is no untested backlog to catch up on. The core and bridge mutation floors returned to 85% and 70% with #926, which triaged the 2026-12-06 survivors.

### Coverage badge

The README carries one badge for the whole project: the line-weighted total over core, bridge, gen and cpp, rounded down to a whole percent. The badge colour follows the gate floors above: green while every component clears its line and branch floors, amber while any figure sits within five points of its floor, red while any figure misses its floor. The badge links to the detail page beside it, which lists every component with its line and branch figures, its floors and the measurement date, all drawn from the coverage gate's own reports after a green coverage job on master, never typed by hand. A figure older than thirty days carries its measurement date in the badge text. The per-component SVGs stay published for one release so existing links keep working, then they go. Coverage says what ran; mutation testing runs on top of it, and the nightly scores live on the [robustness page](robustness.md).

## 7. When tests run

| Moment | What runs | Time budget |
| --- | --- | --- |
| While editing | `make test CORE=1` (or the component being changed) | Seconds |
| `pre-commit` hook | Format, whitespace, and a `-Werror` core build of the touched files | Under 30 s |
| `pre-push` hook | Host-only fast gates (force-push refusal, prose, changed-format, pushed commit messages), each with a hard per-step timeout inside a five-minute budget; no container call, no suite lane | Seconds typical |
| Takeoff (`make pre-pr-check TEST=1`) | The stale fast gates locally (the `local` task: `lint`, `commits`, `core`, `gen`, `cpp`, `docs`); scopes named on the command line and `R2S_FULL=1` still run locally | Cheap, minutes |
| Every PR | Unit, component, contract, integration on posix, simavr scenarios, fuzz smoke (60 s per target), sanitizers, coverage, spec coverage, budgets, build matrix, golden, docs snippets | Under 20 min wall clock, in parallel jobs |
| Nightly | Long fuzzing (30 min per target), seed-corpus coverage report, gated mutation testing, extended property and model-based runs, fault-injection soak on posix (2 h, seeded), clean soak on simavr (2 h), big-endian, Rolling, e2e isolation pairs | Hours |
| Release | On a tag the nightly caller and the e2e isolation pairs gate the publish, then `scripts/build-release-artifacts.sh` builds the Arduino zip and the Python sdist and wheel | |

When the PR suite exceeds its budget, the slowest tests are made faster or moved down a level; the budget is not raised without the maintainer's approval.

A green push does not mean a green PR. The pre-push hook runs only
host-only checks that answer what the push itself did: the force-push
refusal, the prose gate, the changed-format gate, and the pushed commit
messages. Each gated step carries a hard per-step timeout
(`R2S_PRE_PUSH_TIMEOUT`, 90 seconds by default) inside an overall
five-minute budget, so a hung step fails the push instead of holding a
worker. The hook makes no container call and runs no suite lane. The
takeoff (`make pre-pr-check TEST=1`) runs the stale fast gates locally
(the `local` task: `lint`, `commits`, `core`, `gen`, `cpp`, `docs`).
Everything else (`scripts`, `bridge`, `ament_lint`, `coverage`,
`examples`, `budgets`, `readme`, `fuzz`, the end-to-end legs, `esp32`,
`pic`, `platformio`, `stm32`, `rp2040`, `nightly`) runs in
CI on every pull request, where parallel jobs keep it fast: `lint`,
`core`, `gen`, `cpp` and `docs` in their same-named `ci.yml` jobs,
`commits` in the `pr-title.yml` workflow, and the rest in the jobs
`tools/ci_jobs.py` maps them to. The `soak` scope and the nightly-only
jobs stay schedule-only and never run on a pull request. A failure there
still blocks the merge, no matter how green the push was.

Each Taskfile task lists the files its section reads (`Taskfile.yml`), and the lint and commits tasks always run. `tools/taskfile_coverage.py` fails the lint section on a tracked file no task lists, so adding a file the suite should cover means listing it, and files no section reads carry their reason in that script's allowlist. A task also has to list the scripts its runners execute: `tools/test_ci_jobs.py` follows each task's `cmds` through the runners it names, cut to the scope the task sets, and fails when an invoked `scripts/` or `tools/` file is missing from that task's sources, so a helper cannot drop out of selection unnoticed. Scopes named on the command line select their tasks, and `R2S_FULL=1` forces them. CI is where the suite runs: the plan gates each section job on the jobs the pull request's files can affect, and a PR merges only on green CI.

Suites share nothing: every section that starts ROS nodes (bridge, coverage, e2e) leases its own DDS domain from one slot pool (`scripts/e2e-lease.sh`), and the e2e legs take a Zenoh router port from the same slot, so two suites on one host never see each other's topics.

Two locks serialize suites. The per-tree lock (`scripts/suite-lock.sh`) stops a second run of one tree; it refuses at once unless `R2S_SUITE_LOCK_WAIT=1` queues it. The host-wide gate in `scripts/ci-test.sh` caps how many suites run at once across trees: each suite holds one of `R2S_SUITE_SLOTS` slots (default 2) under the shared cache, so a push from a second worktree waits instead of oversubscribing the host. A suite that finds every slot taken waits up to `R2S_SUITE_HOST_WAIT_SECS` (default 1800) and then stops with a clear message instead of hanging; `R2S_LOCK_NOWAIT=1` refuses at once. Two slots fit a small shared host because one full suite drives about a core while short local runs drain in seconds; raise the cap where suites must run side by side, such as the e2e isolation pairs. A nested run inherits its ancestor's slot, so script tests starting fixture suites never deadlock a single-slot host. Slot 0 maps to the domain and port each leg always used (89 for the e2e legs, 0 for bridge and coverage), so a lone run and CI keep their domains. An explicit `R2S_E2E_DOMAIN_ID` skips allocation; `R2S_E2E_DOMAIN_BASE` shifts the pool and defaults to 89.

The SCRIPTS scope runs in CI as one job per shard over the collected node ids, spread round-robin in sorted order (`scripts/shard_nodes.py`, selected with `pytest --shard`), so the split is deterministic and every test runs in exactly one shard. `make test SCRIPTS=1` still runs the whole scope locally unless `SCRIPTS_SHARD` names a shard. The e2e isolation pairs (`tests/e2e/test_isolation.py`) run in the nightly workflow instead (`make test NIGHTLY=1` locally). A pull request runs them only when the plan selects the nightly scope; master pushes, manual runs and version tags run them in full, which keeps the PR critical path under its budget.

## 8. Keeping the tests honest

- **Flaky tests are bugs.** A test that fails without a code change gets an issue and is fixed at the root cause. Only the end-to-end runners retry, and only once per scenario with the recovery counted in flakes.txt; unit and component tests are never retried automatically, skipped or quarantined to get green (the ground rule in `AGENTS.md`).
- **Tests are reviewed first.** The reviewer agent and the maintainer read the tests before the code: do they cover the ticket's acceptance criteria, the boundaries and the error paths, and would they fail if the code was wrong?
- **Golden files and vectors change only on purpose.** A diff under `gen/tests/golden/` names its reason on a `Goldens:` line in the PR body, and a diff under `spec/vectors/` on a `Vectors:` line.
- **Fakes are tested.** The fake port, fake transport, manual clock and posix virtual MCU have their own tests against the real components' contracts.
- **Coverage and mutation results are published** per PR (coverage) and per night (mutation), so regressions are visible.

## 9. Test layers in CI

| Layer | What | Tooling | Runs |
| --- | --- | --- | --- |
| Core unit and component | CRC, rCOBS, varint, framer, ring, session, time math, log encoding, codec, topic accessors, each error path; on the minimal, default and full feature builds | Unity, CMake/CTest, gcc and clang, `-m32` build too | Every PR |
| Core contract | Every vector in `spec/vectors/` through the C code | Unity runner generated from YAML | Every PR |
| Core sanitizers | Unit tests under ASan and UBSan | clang | Every PR |
| Bridge sanitizers | Bridge gtests under ASan and UBSan, with LSan suppressions for leaks outside this repository in `bridge/lsan_suppressions.txt` | `scripts/bridge-test.sh` with `R2S_BRIDGE_SANITIZE=1` | Every PR, jazzy leg only |
| Bridge thread sanitizer | The threaded bridge tests under TSan, with suppressions for races outside this repository in `bridge/tsan_suppressions.txt`; required since #942, after #969 fixed the Router and LinkWaitable races the advisory leg had reported (#800) | `scripts/bridge-test.sh` with `R2S_SANITIZE=thread` | Every PR on the bridge scope, master push and manual run, jazzy leg only |
| Core model-based | Session against the Python model through `libr2s_host` | hypothesis + ctypes | Every PR (bounded), longer nightly |
| Coverage and spec coverage | Line, branch, spec IDs, error paths | gcovr, coverage.py, `tools/spec_coverage.py` | Every PR |
| Mutation testing | Core, C++ layer, generator, bridge logic | Mull, mutmut (R13) | Nightly |
| Zone check | Core free of function pointers, float operations and C++ includes | `tools/zone_check.py` on object files | Every PR |
| Big-endian | Core unit tests on a big-endian target | qemu-user (for example s390x) | Nightly |
| Fuzzing | rCOBS decoder, framer with a dictionary, codec with every descriptor at two nest depths, structure-aware session input (framed records plus application calls) with a dictionary, bridge session, bridge converter; the codec and converter targets round-trip every accepted input | libFuzzer; corpora in `core/fuzz/corpus/` and `bridge/r2s_bridge/fuzz/corpus/`, a per-target cache across nights, session seed-coverage floors | 60 s per target on PRs, 30 min nightly or on PRs labelled `fuzz-long` |
| Generator unit and golden | Config validation, [bounds](message-bounds.md), naming and collisions, error messages; generated files for example configs | pytest; `make regen` for intentional changes | Every PR |
| Generator property and differential | Random message definitions and values: generate C, compile on host, round-trip, compare with the reference | hypothesis + host gcc | Every PR (bounded), more nightly |
| Generator hashes | RIHS01 equals the installed type support's hash for bundled types, per distro | pytest in the ROS containers | Every PR |
| C++ layer | Static and runtime APIs: registration, dispatch, construction order, registration-after-spin error | Host builds + avr-g++ compile tests | Every PR |
| Bridge unit and component | Session with a fake transport and manual clock, converter against rclcpp serialization, estimator with a simulated drifting clock, rate limiting and bandwidth cap | gtest via `ament_cmake_gtest` | Every PR |
| Integration, posix | Bridge plus the posix virtual MCU over a pty: the key scenarios, on both registration paths | launch_testing | Every PR, RMW matrix |
| Fault injection | A pty proxy that flips bits, drops, duplicates and inserts bytes, truncates frames and resets the MCU mid-session | launch_testing + `tests/harness/` | Every PR (short), nightly fault-injection soak on posix (seeded, at least an hour of faults) |
| System, AVR | The same scenarios against firmware in simavr (ATmega328P, ATmega2560), UART on a pty | simavr harness, `tests/harness/simavr/` | Every PR |
| System, PIC | The handshake vector's frames scripted into the simulated UART at the transcript's times, every reply compared to the vector. epic-cc 0.8.0 cannot yet compile a firmware whose port stores through the read buffer, so `ci/pic-sim-baseline.txt` records that gap: the run warns and skips the simulator until a compiler release closes it, and fails on any other compiler failure or on a gap that stops reproducing | `make pic-sim`, MPLAB SIM in its own image | Nightly |
| Soak | Two hours of traffic on posix under seeded faults and on simavr clean | launch_testing | Nightly |
| Build matrix and docs | Examples for Uno and Mega (both registration paths), PlatformIO, bare AVR; every code snippet in `README.md` and `docs/` extracted and compiled | `arduino-cli`, `pio ci`, make | Every PR |
| PIC canary | Core and static C++ compile with epic-cc for PIC16F1938 (compact build) and PIC18F4550 (full feature set) | epic-cc release bundle | Every PR from Phase 2, advisory until Phase 5 |
| Budgets and performance | Flash, RAM and worst-case stack per example and tier; cycles per byte for framing and codec in simavr | avr-size, `tools/stack_report.py`, simavr cycle counts | Every PR |
| Hardware in the loop | Real Uno and Mega | Maintainer-run checklist, tracked in #95 | Maintainer-run (`make hardware-check`) |

Docs snippets follow `tools/snippets_check.py --help`. A fence tagged `c`,
`cpp` or `python` is code and must compile. A fence tagged `sh`, `console`,
`text`, `json` or `yaml` shows usage or data and is skipped, listed as
skipped by tag; any other tag is an error. A snippet that cannot compile
yet carries its ticket alone on the line above the fence. C and C++
snippets compile against the core headers plus the staged
generated-header fixtures, so snippets using `r2s_generated.h`,
`r2s_bundled.h` or `ros2serial.h` compile instead of being skipped.
A snippet includes at most one of `r2s_generated.h` and `r2s_bundled.h`,
which define the same message structs; including both fails the check.
A snippet that never
compiles keeps its ticket with the reason after a colon:

```text
The marker lives inside a fenced block, so the check reads it as text:

    <!-- snippet: skip until #94 -->

    <!-- snippet: skip until #75: template placeholders, never literal C -->
```

A tagged fence shown only as literal text, for example inside an indented
block, carries the same marker alone on its own line at columns 0 to 3
directly above it. The check skips the example without compiling it:

<!-- snippet: skip until #193: literal fence syntax example, never compiled -->
    ```c
    int x = 1;
    ```

## 10. Key end-to-end scenarios

In `tests/e2e/`, each a launch_testing test parameterized by registration path, on the backends its tag names (posix, avr, or both; scenario 5 runs as a bridge component test instead, and none runs on hardware yet):

1. [posix, avr] Handshake completes within 3 s of the MCU's HELLO, as the bridge reports it; `ros2 topic list` shows the announced topics within a further generous timeout.
2. [posix, avr] MCU publishes Float32 at 50 Hz for 10 s; the host receives at least 99% with correct values.
3. [posix, avr] Host publishes Twist; the MCU echoes it on a test topic; values match after the narrow round trip. The handshake reads from bridge state within 3 s and the echo topics wait on the graph within a further generous timeout, so discovery never spends the echo budget.
4. [posix, avr] Launch remapping and namespace apply to the MCU's topics.
5. [component] A type hash mismatch rejects only that topic, with an error naming the type. The bridge component tests cover this one; no end-to-end scenario runs it.
6. [posix, avr] Unplug (close the pty) and replug: CONNECTED again within `boot_wait_ms` + 3 s without restarting the bridge. The avr leg runs one board under the first RMW only, so the added wall clock stays within the e2e-avr budget.
7. [posix, avr] MCU reset: detected within 500 ms (HELLO in reply to a heartbeat), re-handshake follows; publishers are kept when the table is unchanged. The avr leg runs one board under the first RMW only, so the added wall clock stays within the e2e-avr budget.
8. [posix] Time sync: with a simulated MCU clock off by 5000 ppm, the median of the ten least delayed of at least fifty stamps in a ten second window stays within R2S_SYNC_BOUND_NS nanoseconds of host time after the initial burst. The judge ranks stamps by lag, never by error magnitude: a probe reads the clock late, never early, so an all-stamp median measures the host scheduler as much as the MCU clock, and ranking by error lets a real error hide behind starved samples. The scenario judges up to three windows and the run passes when a majority of the windows lands within the bound: under CPU contention the corrections let the clock read milliseconds ahead for seconds and then pull it back, so one such window cannot fail the run, while a clock genuinely off by milliseconds fails every window. The bound defaults to 5000000 for the shared host; the nightly lone suite runs scenario 8 alone against the strict 1000000 instead, rerunning a failed scenario once before the job may fail. The concurrent isolation pairs skip this scenario through R2S_E2E_SKIP; the standalone legs keep judging it.
9. [posix, avr] Log messages at each level appear on `/rosout` with the right severity and logger name. The avr leg runs one board under the first RMW only, so the added wall clock stays within the e2e-avr budget.
10. [posix, avr] Fault injection at 1% byte corruption: no crash, the counters match the injected faults, and delivery recovers on the next frame. The avr leg runs one board under the first RMW only, so the added wall clock stays within the e2e-avr budget.
11. [posix] A subscribed message that exceeds a bound is dropped, and the bridge logs the topic and the field path.
12. [posix, avr] Link saturation: the MCU publishes more than the link carries; publishes return `R2S_ERR_TX_BUSY`, no frame is corrupted, and the counters report it.
13. [posix] Parameters: the bridge declares the MCU's parameters as its own ROS parameters after the handshake; a ROS parameter set reaches the MCU over the reliable channel, and a re-handshake re-pushes the current values.
14. [posix, avr] Services: a ROS call to the MCU's service returns the MCU's answer, and the MCU's call to a ROS service returns its answer. On posix the C firmware and the C++ services firmware serve it, so both run the scenario and the runtime and static C++ legs skip it; on avr the service example firmware runs it.
15. [posix] Actions on posix: a ROS action goal reaches the MCU's spin action and comes back, both ends. A second goal while one runs is rejected, a cancel ends canceled, and a disconnect and an MCU reset mid-goal each abort the goal. Only the C firmware serves actions, so every other leg skips this scenario.
16. [avr] Actions on avr: the same goal round trip on the emulated slice, with feedback and the result, a rejected second goal, a cancel, and abort on disconnect and reset.
17. [avr] Custom interfaces on avr: an interface package's own message, service and action reach a firmware built from the generated static API. The MCU's message arrives with its fields decoded, a ROS call to the firmware's service returns the firmware's answer, and a ROS goal reaches its action, sends feedback and returns a result, while a cancel ends a goal canceled. The firmware is the custom-interface example, generated by `r2s-gen` from the package beside it, so the types on the wire are the package's, not the bundled snapshot's.
18. [avr] Custom interfaces through the runtime route on avr: the same interface package's message, service and action reach a firmware that registers them with `r2s::Publisher`, `r2s::Service` and `r2s::action::Server`, over a type library `r2s-gen types` emits. The four exchanges of scenario 17 run again, so both routes reach the bridge with the same custom interface, and the sketch hand-writes no action struct and no `r2s::action::traits`.
19. [avr] Custom interfaces through the X-macro route on avr: the same package's message reaches a firmware that names it in an `R2S_TOPICS` row, with the library `r2s-gen types` emits from that package. The message arrives with its fields decoded and the counter in order, so the route announces and encodes it as the static route does.
20. [posix] QoS override on posix: with `qos.overrides` naming `battery` reliable, a default reliable subscriber receives the best-effort MCU topic's flow in every posix leg, Zenoh included.
21. [posix] Two links in one process on posix: two Bridge components share one container in separate namespaces, each framing only its own firmware's flow; each bridge reports its own firmware's node name and counts no cross-link CRC errors.

These scenarios prove the system's user-visible goals. Edge cases of the parts they exercise are tested at the lower levels, not here.

## 11. Tickets this adds

| ID | Ticket | Deps | Acceptance |
| --- | --- | --- | --- |
| T1 | Core test support: state structs with `r2s_test_reset()`, the scriptable fake port and its own tests, randomized test order | C1 | A test can script a full handshake byte by byte and assert on decoded TX frames |
| T2 | Spec IDs in `spec/protocol.md` and `tools/spec_coverage.py` | S1, B4 | CI fails on an uncovered ID and on a test naming an unknown ID |
| T3 | `libr2s_host` and the Python session model; model-based tests | T1, C8, G4 | Hypothesis state machine finds a deliberately injected session bug |
| T4 | Coverage gates per component, changed lines plus floors | C1, G1, H1 | A PR with an uncovered changed line, or below a floor, fails |
| T5 | Mutation testing nightly with triage report | R13, T4 | Report published; a deliberately weakened test shows up as a surviving mutant |
| T6 | Docs snippet extraction and compilation | B2 | A broken snippet in `README.md` fails CI |
| T7 | Soak job (posix under seeded faults, simavr clean, 2 h nightly) | V1, V3 | Runs nightly; fails on a counter mismatch, a missed recovery, a wedged reliable channel or memory growth |
| T8 | Bridge test support: `Transport` and `Clock` interfaces, fake transport, manual clock, with their own tests | H1 | Bridge session tests run without an rclcpp executor |
| R13 | Mutation testing tools for C, C++ and Python (Mull, mutmut, alternatives): accuracy, speed, CI fit | | Recommendation with a trial run on the core and the generator |

# AGENTS.md

ros2serial brings rosserial's experience to ROS 2: publish and subscribe from small microcontrollers, down to 8-bit AVR and PIC, over a serial link to a regular ROS 2 node. It has three parts: a portable C99 core for the MCU (with an optional C++ layer), a Python code generator (`r2s-gen`), and a C++ bridge node (`r2s_bridge`). This file is the normative rulebook for agents and humans; anything that contradicts it loses. `CONTRIBUTING.md` links here instead of repeating it.

## The one idea that matters most

**The spec and the vectors are the product.** The C core, the Python reference codec and the bridge are three implementations of `spec/protocol.md`, and `spec/vectors/` is how they prove it. Behavior that crosses the wire changes in the spec and the vectors first, in the same PR as the code. Read `docs/00-design.md` (Part I for the why, Part II for the exact specification) before touching code.

## Principles

1. **One entry point.** Everything a contributor or an agent runs goes through `make`. No step lives only in a README.
2. **Local equals CI.** CI runs the same script in the same image as `make test`. A check that only CI runs, or only a laptop runs, does not exist.
3. **Text artifacts at every boundary.** A frame is a hex string, a message is a vector file, a generated file is a golden snapshot. A failure bisects to a boundary before anyone reads code.
4. **Correct over silent.** Unsupported input fails with a precise message. Never "fix" an error by producing wrong bytes.

## Repository layout

`docs/00-design.md` Part II carries the layout. A directory keeps its `.gitkeep`
only while it is empty: the pull request that adds its first file deletes it.
`scripts/check_layout.py` fails on a placeholder left in a directory that holds
tracked files.

## Build and toolchain

Users install into native ROS workspaces with rosdep and colcon, run the bridge
with ros2 launch or ros2 run, and prepare firmware through the installed
r2s_gen executables and Arduino CLI. The make and Docker rules below govern
repository development and CI, not installation into a robot workspace.

- Contributor builds and validation run in the Docker dev image: avr-gcc and avr-libc, arduino-cli with a pinned AVR core, a host gcc of version 10 or newer, ROS Jazzy, simavr, Python tooling. Nothing toolchain-related is installed on the host.
- Stages: `base`, `dev`, `ci` (an empty alias of `dev`), `release`. The container runs as the caller's uid locally and the runner's uid in CI, so files stay host-owned.
- Every pinned version lives in `ci/versions.env`. **A pin is a migration, not housekeeping:** the pins set code size and behavior, which the budgets measure, so bumping one is its own PR with the size report showing the effect.
- Caches live under `~/.cache/ros2serial/`. No registry cache or dedicated builder: the image builds from apt and pip in minutes, and CI keeps its layers in the GitHub Actions cache (`.github/actions/dev-image`).
- Inside the image `R2S_IN_IMAGE=1` is set, so `make` targets run their command directly instead of through `docker run`. The pinned avr-gcc version is checked when the image builds, because the apt package itself cannot be pinned.

| Target | What |
| --- | --- |
| `bootstrap` | First-time setup: host deps check, git hooks, dev image |
| `doctor` | Report what setup is missing, change nothing |
| `image` | Build the dev image (content-addressed tag, idempotent) |
| `shell` / `exec CMD='...'` | Interactive shell / one-off command inside the image |
| `test` (`CORE=1`, `GEN=1`, `BRIDGE=1`, `CPP=1`, `SCRIPTS=1`, `E2E=posix`, `E2E=avr`, `COVERAGE=1`, `DOCS=1`, `EXAMPLES=1`, `BUDGETS=1`, `FUZZ=1`, `README=1`, ...) | Runs the stale `Taskfile.yml` tasks, optionally scoped; `R2S_FULL=1` forces all |
| `check` | Runs the scopes the diff needs, plus the fast gates |
| `test-core` | Same as `make test CORE=1` |
| `test-gen` | Same as `make test GEN=1` |
| `test-bridge` | Same as `make test BRIDGE=1` |
| `test-cpp` | Same as `make test CPP=1` |
| `test-scripts` | Same as `make test SCRIPTS=1` |
| `test-all` | Runs the whole suite, unscoped |
| `e2e-posix` | Same as `make test E2E=posix` |
| `e2e-avr` | Same as `make test E2E=avr` |
| `pytest` ARGS=`...` | Runs one pytest file or node in the image |
| `ctest` ARGS=`...` | Reruns core unit tests by name in the image |
| `ci-local` | The exact CI run, unscoped, in the `ci` image |
| `hardware-check PORT=... BOARD=<name in boards.list>` | Checks a real board end to end: flashes `button_led`, samples `/button`, reads the counters, drives `/led` and prints one report with a verdict |
| `capture-tutorial-shots` | Capture the tutorial screenshots headless from the IDE (`PORT=<board device>`) |
| `release-preflight` | Say go or no-go for cutting a release from HEAD |
| `fuzz TARGET=<name>` | Run one libFuzzer target for 60 s |
| `size-report` | Regenerate the flash, RAM and stack report |
| `capacity-report` | Regenerate `docs/capacity.md` and the measurements behind it |
| `bench-bridge` | Measure the bridge's idle and 10 Hz CPU plus full-rate throughput over a pty pair |
| `bench-latency` | Measure host-to-MCU publish-to-echo latency over a pty pair |
| `bench-floor` | Measure the idle floor per RMW under an empty node |
| `bench-profile` | Profile one idle minute of the bridge over a pty pair |
| `bench-executor` | Compare single-threaded spin with the events executor |
| `bench-usb` | Measure host-to-MCU latency over a real port (`PORT=...`) |
| `vectors` | Validate every vector file |
| `regen` | Regenerate every version-stamped generated file (goldens, example and cpp libraries, posix sources) |
| `bounds-table` | Refresh the limits table in [docs/message-bounds.md](docs/message-bounds.md) from `r2s-gen limits` |
| `rosdoc2` | Advisory API docs build: doxygen counts plus rosdoc2 per package |
| `fmt` / `lint` / `check-warnings` | Formatting, linters (advisory), warnings (hard gate) |
| `lint-docs` | Check mermaid blocks in the docs with mermaid's own parser (needs host docker) |
| `bigendian` | Cross-build the core for s390x and run the suite under qemu (host-only, needs docker) |
| `pic-sim` | Run the PIC18F4550 firmware in MPLAB SIM, comparing every reply to a frozen vector (host-only, needs docker) |
| `setup-hooks` / `pre-pr-check` | Install hooks / run the takeoff ritual |
| `help` | List all targets |

## Working on an issue

Work is plain GitHub issues.

- Every ticket is an issue with `area:*` labels (`area:core`, `area:gen`, `area:bridge`, `area:cpp`, `area:spec`, `area:ci`, `area:ports`) and its hard dependencies listed as `Depends on #N`.
- An issue labelled `needs-hardware` needs real boards to finish.
- **Open the pull request when it is ready for review,** from your worktree branch, with `Closes #N` and the issue's `area:*` labels.
- Branch names: `<type>/<issue>-<slug>`, for example `feat/42-rcobs-encoder`.
- **One ticket at a time, from `master`.** A PR is not stacked on another PR's branch: a squash drops the parent branch's commits, so a stacked PR's diff would carry its parent's work again. A ticket branches from `master` and targets `master`.
- **Merge `master` in when it moves on.** Every merged PR advances `master`, so an open branch falls behind it. Merge `master` into the branch (`git merge origin/master`) and push; that is an ordinary push. The PR keeps its whole history, merge commits included, and the squash lands only the PR title. Do not rebase a pushed branch: that is a force push, which the pre-push hook refuses, and it is for the rare case where the maintainer approves one.

## Worktrees

- One worktree per ticket under `.worktrees/`, never work on `master`. Remove it only after the PR merges: the branch must stay reachable for review.
- `guard-main-clone` refuses builds from the main clone while worktrees exist (overridable for one-offs), because two agents building in one directory corrupt each other's builds.
- Build directories are keyed by worktree path, and builds sharing one directory are serialized with a lock (`scripts/with-build-lock.sh`). A run waits for the lock, because a build directory is a resource the runs of one tree share. The suite's own lock is different: it refuses a second run rather than queueing it, so a second suite never waits behind the first and then tests a tree the first one changed. The lock is keyed by the tree (`scripts/suite-lock.sh`), and a copy made inside a container takes its lock in that container's own temporary directory, so two containers' copies never collide. Set `R2S_SUITE_LOCK_WAIT=1` to queue instead, and `R2S_LOCK_NOWAIT=1` to make a build lock refuse. A second, host-wide gate in `scripts/ci-test.sh` caps suites across trees at `R2S_SUITE_SLOTS` (default 2), waiting up to `R2S_SUITE_HOST_WAIT_SECS` before it refuses; `R2S_LOCK_NOWAIT=1` refuses at once.

## Development cycle

- Inner loop in the container: `make shell`, then `make test CORE=1` (or `GEN=1`, `BRIDGE=1`, `E2E=posix`). Compile examples as the README walkthrough does.
- **Tests first.** The first commit of a PR adds tests, vectors or fuzz corpus entries that fail. Bugs are fixed by first reproducing them in a test.
- **`docs/01-testing.md` is normative:** how code must be written to be testable, what to test at which level, coverage, mutation and spec-coverage gates, and the rules for the tests themselves. Read it before writing any code.
- Behavior that crosses the wire is specified by a conformance vector before any code is written. The first message vectors are computed by hand; the Python reference must reproduce them before it generates any further vector.
- Bisect by artifact before reading code: is the vector right, does the reference reproduce it, does the C core, does the bridge? `r2s-gen vectors` prints a payload; the fault-injecting proxy logs every frame as hex.

## Review gate and takeoff ritual

**Approval gate.** Brainstorm, design, approve, implement. Present a design and stop until the maintainer says yes, even for work that looks small. A seed ticket whose acceptance criteria already fix the design counts as approved.

**Review gate.** When the change is done, hand the diff to a separate reviewer agent with the ticket and the relevant sections of the design and the spec. Address the findings or explain why not, and record the outcome under `## Review` in the PR body. Only then run the ritual.

**Takeoff ritual (`make pre-pr-check`).** It exits 1 with the exact fix list while anything blocking is outstanding:

1. Working tree clean. A branch behind `origin/master` merges it in only when the two diffs overlap or conflict; otherwise the ritual notes how far behind it is and passes, because CI tests the merge result.
2. Work is in a `.worktrees/` worktree, not on `master`.
3. No plan files in the final diff, wherever they are written; load-bearing decisions explained where they apply, in the same commit.
4. Commit hygiene: Conventional Commit subjects, at most 3 lines, no trailers, no em-dashes, no whitespace errors. The title the PR will carry is checked against the commits, so it carries their strongest type and any `!`.
5. Warnings: C and C++ builds clean under `-Werror` (`make check-warnings`), cppcheck clean, UBSan clean on host builds.
6. Lint: ruff, clang-format, ament linters.
7. Zone check: `tools/zone_check.py` (no function pointers, float operations or C++ includes in `core/`).
8. Spec sync: if `spec/protocol.md` changed, vectors changed in the same PR. A vectors-only PR passes when every rule ID its vectors cover is already defined there; a vector naming an unknown rule fails.
9. Prose: `scripts/prose_check.py` lists every added comment block; the mechanical rules (20-line cap, no separator art, no narrative, no em-dashes) fail the ritual. Content judgment stays with the author.
10. PR body: real newlines, `Closes #N`, a `## Review` section.
11. Hooks installed.
12. README and docs freshness: a pull request touching the user-visible surface in `ci/docs-surface.txt` updates `README.md` or `docs/` in the same PR, or its body carries a `docs: not needed` line with the reason; the `docs-surface` check blocks the merge otherwise.
13. `make pre-pr-check TEST=1` runs only the stale fast gates locally (the `local` task: `lint`, `commits`, `core`, `gen`, `cpp`, `docs`); a fresh tree is a fast no-op once every checksum matches. Scopes named on the command line and `R2S_FULL=1` still run locally. It leaves `scripts`, `bridge`, `ament_lint`, `coverage`, `examples`, `budgets`, `readme`, `fuzz`, the end-to-end legs, the port builds (`esp32`, `pic`, `platformio`, `stm32`, `rp2040`) and `nightly` to CI; `soak` stays schedule-only. CI is where the suite runs: it still runs everything on the merge with master, and a PR merges only on green CI. A green push does not mean a green PR.

Write PR bodies to a unique file under the cache, which the dev image can see (`mktemp "$HOME/.cache/ros2serial/pr-<issue>-XXXXXX.md"`), and pass it as `make pre-pr-check PR_BODY=<file>`. Never use an inline `\n` string, and never a shared fixed path such as `/tmp/pr_body.md`, which another agent can overwrite.

Pass the title the PR will carry as `make pre-pr-check PR_TITLE="<title>"`, so the ritual checks it against the commits before the PR exists. Without it the ritual says the title was not checked.

## Commit hygiene

- Conventional Commits, single subject line, at most 3 lines in total: `feat(core): ...`, `fix(bridge): ...`, `docs(...)`, `test(...)`, `ci(...)`, `build(...)`, `chore(...)`, `refactor(...)`, `perf(...)`, `revert(...)`. The scope is the area (`core`, `gen`, `bridge`, `cpp`, `spec`, `ports`, `docker`, `ci`). `scripts/commit_check.py` enforces these rules on every commit in a PR, because the squash is made from those commits, and on the PR title, because the title is the subject that lands on `master`.
- **Never `Co-Authored-By:` or any other trailer, and no em-dashes.** The commit-msg hook rejects both. Git history is the record; the commit message is the maintainer's.
- **Breaking changes carry `!`.** Breaking means a change to the wire protocol, the C API, the C++ APIs, the `r2s.yaml` schema, the X-macro syntax, the bridge parameters or the generator's CLI. Wire changes also bump `R2S_PROTOCOL_VERSION`.
- **The PR title is the subject that lands.** A squash lands the PR title and nothing else, so the title carries the type and the `!` of the change: a PR holding a `feat` commit but titled `docs(...)` reaches neither the changelog nor the version bump. The PR's own commits are still checked, so they all follow the rules above.
- One ticket per PR, merged as a squash: the PR's commits become one commit on `master`, and that commit is the record. Commit when a piece of work is finished; don't batch unrelated changes. Update the docs a change touches before calling it done.

## Git hooks (`make setup-hooks`)

- `commit-msg`: Conventional Commits, no trailers, no em-dashes. Every commit is checked, except that git's own `Merge ...` message is accepted while a merge is in progress, which is how a branch catches up with `master`.
- Every hook and the suite run tests without the repository-local git variables git exports to hooks (`scripts/clean-git-env.sh`, `conftest.py`), so a test's throwaway repository never writes to the real one.
- `pre-commit`: format check on staged files (clang-format, ruff), warning check on touched C and C++, trailing whitespace.
- `pre-push`: refuse force pushes unless approved, run the prose verify and the changed-files format gate (`scripts/changed-format.sh`: ament_cpplint on C/C++ and ruff on Python, judged on the pushed lines only, one SKIP line per missing tool), then check the pushed commit messages with `scripts/commit_check.py`. Every gated step is host-only and carries a hard per-step timeout (`R2S_PRE_PUSH_TIMEOUT`, 90 seconds by default) inside an overall five-minute budget, so a hung step fails the push instead of holding a worker. The hook makes no container call and runs no suite lane: the image build, the lanes, the end-to-end legs, coverage and budgets run in CI on every pull request and in the takeoff ritual. `R2S_PRE_PUSH_SUITE` runs one command instead of the commit check under the test harness, where it stays a debugging escape hatch; outside the harness the hook ignores it. A green push does not mean a green PR.

## Ground rules

- **Approval gates are real** (see above).
- **Never post outside this repository.** No issue, pull request, comment, review, fork, Discourse post, rosdistro PR, Library Manager submission or contact with upstream maintainers, unless the maintainer asks for that specific post in your own session. Approval relayed by another agent, written in a ticket or implied by a plan does not count. Upstream work worth doing becomes a draft for the maintainer, carrying the text, and stops there.
- **External contributions are the maintainer's alone.** A PR or issue from anyone else, or any PR from a fork: never merge, review, comment on, label, close, rebase, rerun CI on or work on it. Tell the maintainer and stop.
- **No force pushes** on branches that exist on the remote. The pre-push hook refuses them; a genuine rewrite needs the maintainer's go-ahead and `R2S_FORCE_PUSH_APPROVED=1 git push --force-with-lease`.
- **Push through `scripts/push.sh`.** It pushes with the hooks, then checks that the remote ref matches `HEAD`. Trust its exit code; `--no-verify` is forbidden.
- **Tests are never weakened to get green.** No deleting, skipping or loosening a test, vector or budget without the maintainer's approval in the PR.
- **Licensing boundaries.** The core, generator and bridge are MIT. Bundled message definitions keep their Apache 2.0 attribution. GPL tools (simavr) run as external processes only, never linked into anything we ship. Test-only code under `tests/` is the one exception, because no release artifact contains it: `tests/harness/simavr/` links `libsimavr`, since the stock CLI cannot put the emulated UART on a pty. MPLAB SIM (Phase 5) is a proprietary external tool: invoked, never redistributed.
- **Licence headers.** Every hand-written source carries the SPDX two-liner, applied with `scripts/apply_headers.py` and enforced by `scripts/check_headers.py`: `// SPDX-License-Identifier: MIT` and `// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors`, with `#` in place of `//` for Python, shell, CMake and YAML. Generated output keeps its own notice and stays exempt, along with vendored trees, generator snapshots, `r2s_generated.*` pairs and `.gitkeep` placeholders; `scripts/check_headers.py` names each exemption with its reason. The year is the first year and never bumped. The full MIT text lives only in `LICENSE`. ament_copyright cannot read the SPDX form (#549), so the advisory lint job records its count without failing.
- **No copyrighted documents in the tree.** Link datasheets and application notes; never commit them or paste their content.

## Expression conventions

### Comments

1. **Why, not what.** Comments carry the non-obvious reason, the datasheet fact, the invariant. A comment that restates the line below it is deleted.
2. **A comment must earn its lines.** 2 to 3 lines for a compact reason, up to 20 when the reason needs it, never more (the prose gate fails it). A doc comment on a public function may use the room: a one-line summary, a short body, and one line per parameter, return, throw and precondition.
3. **Doc comments are Doxygen; notes are plain.** A public function carries a `///` summary line plus a `/** */` body with `\param[in]`, `\param[out]`, `\return`, `\throws` and `\pre` as each applies, the way `rcl` and `rclcpp` write them. Short `//` notes stay for inline explanations. `@file` and `@brief` are legal where they add context; separator art never is.
4. **Each language follows its ROS 2 upstream.** The C core and the ports follow the `rcl` header style; the C++ bridge follows `rclcpp`; Python (`r2s_gen`) follows PEP 8 and PEP 257 as `ament_flake8` and `ament_pep257` configure them. The repository stays MIT; only the style comes from upstream.
5. **No narrative.** No "fixed X by doing Y". Verification belongs in the PR. Durable hardware or toolchain facts, with a date, stay.
6. `TODO` and `FIXME` carry a concrete reason or do not exist.
7. **No em-dashes in prose,** in comments, docs or commit messages. Replacing one is a judgment call: rewrite the sentence so it reads well, don't swap characters mechanically. ASCII-art diagrams are the only exception.

### API documentation

- **C headers:** every public function has a Doxygen contract above its declaration in the `rcl` header style: a `///` summary plus a `/** */` body naming each parameter, the return, and the errors and preconditions. For example:
  ```c
  /// Hands the session its parameter table.
  /**
   * Copies each default into its live value; the live values start as the
   * defaults. This runs once at startup, so it stays out of the hot path.
   *
   * \param[in] params the table to install.
   * \param[in] count how many entries params holds.
   * \return R2S_OK on success, R2S_ERR_BOUNDS on a bad table.
   * \pre The caller keeps params alive past the call.
   */
  ```
- **Each core source file** starts with 1 to 3 lines naming its role and its boundary (for example, "framer: bytes in, decoded frames out").
- **C++ layer:** the same Doxygen form in the `rclcpp` style, with C++17 as the language floor; document what template parameters must satisfy. For example:
  ```cpp
  /// Routes one link.
  /**
   * Single-threaded apart from the subscription callbacks, so one mutex
   * guards the pacer and the routes.
   *
   * \param[in] params the pacing parameters to start with.
   * \throws std::invalid_argument on a nonsense param.
   */
  ```
- **Python (`r2s_gen`):** module docstrings stating the module's role; function docstrings in PEP 257 style, the way `ament_flake8` and `ament_pep257` check them. For example:
  ```python
  def encode(payload: bytes) -> str:
      """Encode one payload as hex text.

      Args:
          payload: the raw bytes to encode.

      Returns:
          The lowercase hex text.
      """
  ```

### Docs lifecycle

1. `docs/NN-*.md` is the numbered design series, living documents. `docs/00-design.md` is the design.
2. A load-bearing decision is explained where it applies: in this file, the design or the specification, as plain documentation.
3. No logs or findings narratives on `master`. Live gotchas go here or in the design.
4. Write for a reader who wasn't there, sized to the point being made.
5. No volatile facts in docs: no counts, pasted trees or line numbers.
6. Diagrams only where they clarify what prose would belabor.
7. Third-party code keeps its own style.

## Non-obvious things that will bite you

- **`const` does not mean flash on AVR.** Constant data and string literals are copied to RAM unless placed with `PROGMEM`. Use `R2S_FLASH` and the flash-string macros, and check with avr-size.
- **The Uno resets when its serial port opens** (DTR), then runs its bootloader. A test that opens the port must expect a fresh boot.
- **`double` is 32 bits on AVR and epic-cc.** A test comparing `float64` values must use the narrow round-trip tolerance there.
- **The core never calls a function pointer or does float arithmetic.** The zone check catches it, but design for it from the start: it is what keeps PIC possible.
- **Arduino compiles library sources separately from the sketch.** Library `.c` files never see the sketch's `#define`s, which is why the X-macro list is expanded in a header.
- **simavr runs at its own pace.** Time-sync tests use simulated time, never wall-clock sleeps. Its UART sleeps 1 ms on every RXC/TXC poll while `AVR_UART_FLAG_POLL_SLEEP` is set, which is the default; a harness that wants simulated time to run free clears the flag with `AVR_IOCTL_UART_SET_FLAGS`.

## CI

| Workflow | Trigger | Role |
| --- | --- | --- |
| `ci.yml` | Push, PR and manual | The suite (jobs listed in `docs/00-design.md`, Part II) |
| `pr-body.yml` | PR opened or edited | Fails on literal `\n` or `\r` in the body |
| `nightly.yml` | Schedule | Long fuzzing and fault injection, big-endian, Rolling |
| `cut-release.yml` | Manual | Next version from commits (git-cliff), changelog, release PR, auto-merge, tag |
| `release.yml` | Tag | Pre-release with the attached artifacts; publishes nowhere else |

- The non-code classifier is a single script with an allowlist of non-code paths; anything else counts as code. Workflow files are never exempt.
- Flash, RAM and stack budgets are measured on the PR head and the PR base in the same run and judged by the base commit's script, so a PR cannot relax its own judge.
- PR comments for fork PRs are posted by a `workflow_run` job, since a fork PR's token cannot write.
- **Releases:** one version for the whole repository, in `VERSION`, plus `R2S_PROTOCOL_VERSION`. `cut-release.yml` is the only thing that bumps `VERSION`, and it must open its release PR with a personal access token stored as a secret: a PR opened with the default `GITHUB_TOKEN` never triggers other workflows, so its required checks never run. The repository also needs "Allow auto-merge" enabled, and the tag job only tags a `VERSION` change made by a `chore(release): v<version>` commit.

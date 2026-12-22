# Contributing to ros2serial

This guide takes a new developer from a fresh clone to a merged pull
request. It reads in about ten minutes. [`AGENTS.md`](AGENTS.md) is the
full rulebook for the project. It wins on any conflict. This guide shows
the everyday path. That file settles every question this guide skips.

Timings marked "local" come from a real run on a developer machine.
Timings marked "CI" come from a recent passing run of `ci.yml` on
`master`. Both drift with hardware and load. Treat them as rough sizes,
not promises.

## What you need

Docker, `make` and `git`. Contributor toolchains run in the dev image.
To use ros2serial in your robot, follow the native ROS workspace
[installation guide](docs/installation.md).

The compiler, ROS 2, the simulator and the Python tooling all live in
the dev image. That keeps every machine identical, which is why a local
run matches CI. Nothing toolchain-related is ever installed on the host.

## Your first session

Clone and set up:

```sh
git clone https://github.com/apojomovsky/ros2serial.git
cd ros2serial
make bootstrap
```

`bootstrap` checks the host dependencies, installs the git hooks and
builds the dev image. The first build takes several minutes. On a
machine that is already set up it finishes at once (local):

```text
ok       git
ok       make
ok       docker
ok       docker daemon reachable
ok       dev image ros2serial-dev:9f07976c03ee
ok       git hooks installed
git hooks installed (core.hooksPath = .githooks)
ros2serial-dev:9f07976c03ee is up to date
```

Check that the setup is whole. This command changes nothing:

```sh
make doctor
```

A healthy host prints one `ok` per line (local):

```text
ok       git
ok       make
ok       docker
ok       docker daemon reachable
ok       dev image ros2serial-dev:9f07976c03ee
ok       git hooks installed
```

The image tag differs on your machine. The word that matters is `ok`.

Next, run the gates and the scopes your diff needs:

```sh
make check
```

On a tree whose task checksums all match, this takes a few seconds and runs
no section, so no gate line appears. A section that does run prints its
`== name: ok` line, and the run ends with `all sections passed` once at least
one section passed. A failing gate prints its section without the `ok`. When your diff touches code, `check` also runs each
touched scope, so it takes longer.

Then run one real test scope, the C core:

```sh
make test-core
```

This builds the core and its tests inside the image. It ends with
`== core: ok` and `all sections passed`. It took under a minute locally.
The same scope runs as the `core` job in CI in about two minutes.

`make help` lists the everyday targets: `check`, `test-core`,
`test-gen`, `test-bridge`, `test-cpp`, `test-scripts`, `test-all`,
`e2e-posix`, `e2e-avr`, plus `pytest` and `ctest` for single files or
tests.

## Finding work

Work lives in the
[issues](https://github.com/apojomovsky/ros2serial/issues). Issues
labelled `good first issue` are scoped for a newcomer. Say you are
taking one with a short comment on the issue, so two people never do
the same work twice.

Create one branch per issue, from `master`:

```sh
git worktree add .worktrees/123-short-slug -b fix/123-short-slug master
cd .worktrees/123-short-slug
```

The name is `<type>/<issue>-<slug>`: the commit type (`fix`, `feat`,
`docs`, and the rest), the issue number, and a few words of slug. One
ticket gets one branch and one pull request.

## The loop

1. **Write a failing test first.** It proves the bug exists before the
   fix, and it proves the fix works after.
2. **Make the fix.** Keep it to the one issue. Small diffs get
   reviewed faster.
3. **Run `make check`.** It runs the gates and every stale task, so a diff
   that touches an end-to-end or nightly section runs it here too. CI runs
   the same script, so a scope that is green here stays green there. The
   takeoff sets `R2S_LOCAL=1`, which leaves those slow sections to CI; the
   pre-push hook runs only host-only fast gates and never the suite.
4. **Commit with a Conventional Commit subject.** One line, at most
   three lines total, for example `fix(core): ...`. The scope names the
   area. No trailers and no em-dashes. The style matters because the
   squash merge lands the pull request title as the one commit on
   `master`, and the changelog is built from these subjects.
5. **Open a pull request when it is ready for review.** Put `Closes #N`
   in the body. The link closes the issue on merge. The maintainer adds
   the issue's `area:*` labels, since outside contributors cannot label.

A pull request that touches user-visible surface must also update the
docs. The surface list lives in one file, `ci/docs-surface.txt`: the CLI,
the config schema, the wire format, the generator output, the bridge, the
C++ layer, the examples and the distro pins. Touch one of those and the
`docs-surface` check requires a change under `docs/` or `README.md`, or a
`docs: not needed` line in the pull request body with the reason.

### Warnings are errors in CI only

CMake builds add `-Werror` only when configured with `-DR2S_WERROR=ON`,
which stays off by default. The default keeps the ROS build farm and
anyone building from source on a newer compiler or release going:
warnings stay warnings there. Every build our own CI configures passes
`-DR2S_WERROR=ON`, so a new warning from our code still fails a pull
request, and the farm-shaped checks additionally scan the build log for
warnings from our packages. To build strict locally, pass the flag to
your own configure:

```sh
colcon build --cmake-args -DR2S_WERROR=ON
```

### Git hooks

`make bootstrap` points `core.hooksPath` at `.githooks`, so the hooks that
run on your commits and pushes come from the branch you have checked out,
not from `master`. An unfamiliar branch can carry unfamiliar hooks. Reading
it with `git show`, `git diff` or `git log` never runs them. To run git
without the checked-out hooks for one command, point `hooksPath` at an
empty directory (it need not exist):

```sh
git -c core.hooksPath=/tmp/empty-hooks status
```

Use this for inspection. Your own commits and pushes run with the hooks.

## When CI is red

Each CI job in `.github/workflows/ci.yml` maps to one local target.
Run that target inside the image and you see the same failure CI saw, except
for `mermaid`: `make lint-docs` runs on the host, because it drives the pinned
Node image through Docker:

| CI job | Local reproduction |
| --- | --- |
| `plan` | No local run. Print what a diff selects with `python3 tools/ci_jobs.py --base origin/master` |
| `lint` | `make test LINT=1` |
| `scripts` | `make test-scripts`, or one shard with `make test SCRIPTS=1 SCRIPTS_SHARD=N` |
| `core` | `make test-core` |
| `gen` | `make test-gen` |
| `cpp` | `make test-cpp` |
| `docs` | `make test DOCS=1` |
| `readme` | `make test README=1` |
| `coverage` | `make test COVERAGE=1` |
| `e2e-avr` | `make e2e-avr`, or one shard with `make test E2E=avr R2S_E2E_AVR_SHARD=I/2` |
| `bridge` | `make test-bridge` |
| `bridge-tsan` | `R2S_SANITIZE=thread make test-bridge` |
| `e2e-posix` | `make e2e-posix` |
| `fuzz-smoke` | `make test FUZZ=1` |
| `build-matrix` | `make test EXAMPLES=1` |
| `esp32` | `make test ESP32=1` |
| `stm32` | `make test STM32=1` |
| `rp2040` | `make test RP2040=1` |
| `pic-canary` | `make test PIC=1` |
| `platformio` | `make test PLATFORMIO=1` |
| `e2e-isolation` | `make test NIGHTLY=1` |
| `ament-lint` | `make test AMENT_LINT=1` |
| `mermaid` | `make lint-docs` |
| `budgets` | `make test BUDGETS=1` |
| `isolated` | `make test ISOLATED=1` |

Four jobs have no local twin. `bridge-images` is CI setup: it only reads
`ci/versions.env` to pick the bridge images. `plan` only names the jobs a
pull request's files can affect. `e2e-isolation` runs
the nightly isolation pairs, which need a quiet host. `nightly` runs the
shared nightly jobs on a manual run, when the plan cannot check its tasks,
and on a pull request labelled `fuzz-long`; the schedule starts the same
jobs from `nightly.yml`.

Read the failure in the job log: open the failed job in the Actions tab,
or run `gh run view <run-id> --log-failed`. Fix the cause, not the
symptom, and push the fix. A failure your diff cannot reach may be a
flake: rerun that job once with `gh run rerun <run-id> --failed`. If it
fails again, say so on the pull request instead of rerunning it.

## FAQ

**The dev image is stale.** Rebuild it with `make image`. The tag is
content-addressed, so a rebuild with no changes finishes at once. If
`make doctor` reports the image missing, run `make bootstrap` again.

**Merging without conflicts.** `.gitattributes` routes sources to the mergiraf structural merge driver, generated files to keep-our-side plus regeneration, and one-item-per-line lists to union merge. mergiraf itself is optional: install it (for example with `cargo install mergiraf`) and re-run `make setup-hooks`, which registers this clone's merge drivers. Without it git merges lines as usual.

**A test is flaky.** Rerun just its scope, for example `make test-core`.
The simulator runs at its own pace, so a timing failure that passes
alone and fails under load is usually the load. In CI, rerun the failed
jobs once. If they fail again, report it on the pull request.

**My editor wants headers.** Install nothing on the host. The compilers
and ROS headers exist only inside the dev image, by design. Open a
shell there with `make shell` to browse them.

## The whole flow

```mermaid
flowchart TD
    A["Pick an issue"] --> B["Comment and create a branch"]
    B --> C["Add a failing test"]
    C --> D["Fix the code"]
    D --> E["Run make check"]
    E -->|"red"| D
    E -->|"green"| F["Commit and open a pull request"]
    F --> G["CI runs the touched scopes"]
    G -->|"red"| D
    G -->|"green"| H["Maintainer reviews and squash-merges"]
```

Anything this guide leaves open is settled in
[`AGENTS.md`](AGENTS.md), which stays normative.

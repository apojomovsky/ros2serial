# Release policy

Audit: read against the tree at commit `469a640a` on 2027-01-01 for the
0.8.0 release (ticket #1258). The next release starts from a
fresh read.

This page states what each release supports and carries: the ROS distros, the
cadence, the response intentions, the version rule, and the artifacts. It
opens with the runbook the maintainer follows for every cut.

## Runbook

Seven steps take a release from `master` to its tag: preflight, rehearsal,
dry run, real cut, release merge, audit merge, and tag check. Run each
command as written and compare its result with the expected one before moving
on. Placeholders read `<version>` for the version being cut and `<run-id>`
for a workflow run.

Every Monday the `release-rehearsal.yml` workflow rehearses the whole path
on `master`: the release rehearsal, the isolated build on every pinned
distro, and the cut dry run. A release starts only when the last scheduled
run of `release-rehearsal.yml` is green: check it with
`gh run list --workflow release-rehearsal.yml --limit 1` before the
preflight, and fix the filed `bug` issue first when it is red.

From the real cut in step 4 until the tag lands in step 7, nothing else
merges to `master`, except a fix that unblocks the release checks in step 5.
The tag names the signed release commit, not the tip of `master`, so a merge
in between does not move the release: work that lands early ships in the
next release. Two cases need action instead. A merge before the release pull
request merges, that touches `VERSION`, the generator, or a version-stamped
file, means closing the release pull request and dispatching the cut again,
so the numbers describe the tree they ship with. A merge after the release
commit, that touches `VERSION` or the sign-off, fails the docs gate in step
7, and the audit starts over at the release commit.

1. Preflight. The tree is clean, the branch is `master` level with its
   upstream, and the cut secret is set.

   ```sh
   git status --short
   git rev-parse --abbrev-ref HEAD
   git fetch origin
   git status -sb
   gh secret list
   make release-preflight
   ```

   Success is silence, `master`, one `## master...origin/master` line with no
   ahead or behind, a table naming `R2S_RELEASE_TOKEN`, and a `go:` verdict
   with one go line per check. Any other result
   stops the runbook: commit or shelve the dirty files, switch to `master`
   and sync it, or add the personal access token in the repository settings.
   A `no-go:` verdict names the failing check and the command that fixes it,
   and the preflight exits 0 for go, 1 for no-go, and 2 when it cannot run.
   The real cut pushes with that token because a push with the default token
   never triggers the release pull request checks or the tag run.

2. Rehearsal. Prove the publish path before the cut. The rehearsal runs the
   same gates and the same build a tag run runs, and the publish job starts
   and stops before minting the release token: no tag is pushed and no
   release is created. The rehearsal publish job enters no environment, since
   it spends no credential; the release environment still guards the tag run
   alone. The rehearsal names `--ref master`: the tag runs the workflow at
   the tag, and the tag carries the master tree, so a rehearsal from any
   other tree proves the wrong tree. A branch ref applies only to prove
   unmerged changes to the release path itself (`release.yml` or
   `scripts/build-release-artifacts.sh`): run that rehearsal from the branch,
   then run it again from `master` once the change merges.

   ```sh
   gh workflow run release.yml --ref master -F rehearsal=true
   gh run list --workflow release.yml --limit 1
   gh run watch <run-id> --exit-status
   ```

   Success is exit 0: the gates and the build are green, and the publish job
   runs its guard verdict with the mint, download, checksum, attest and
   create steps skipped. Jobs that do not apply stay skipped; a skipped
   publish fails the rehearsal, and the tag waits until the rehearsal is
   green. On any other result, read the failure with
   `gh run view <run-id> --log-failed`, fix it, rerun the run once with
   `gh run rerun <run-id> --failed`, and stop the runbook when it stays red:
   the cut waits for a green rehearsal.

3. Dry run. Print the next version and the changelog without opening a pull
   request. `bump=auto` follows the commits; pass `minor` or `major` only to
   override it.

   ```sh
   gh workflow run cut-release.yml --ref master -F dry_run=true -F bump=auto
   gh run list --workflow cut-release.yml --limit 1
   gh run watch <run-id> --exit-status
   ```

   Success is exit 0: the prepare job is green and its log carries a
   `next version: <version>` line with the changelog, while the docs gate
   and the tag stay skipped, because a dispatch never gates or tags, and no
   pull request opens. Read the version with `gh run view <run-id> --log`:
   the later steps name that version. On any other result, read the failure
   with `gh run view <run-id> --log-failed`. A log reading
   `nothing to release` means no releasable commit landed since the last tag,
   so there is nothing to cut: land the milestone work first.

4. Real cut. Open the release pull request. The cut opens it with a
   `docs: not needed` waiver for the version stamps, since the docs arrive in
   the audit pull request.

   ```sh
   gh workflow run cut-release.yml --ref master -F dry_run=false -F bump=auto
   ```

   Success is a green prepare that pushes `release/v<version>` and opens a
   pull request titled `chore(release): v<version>` set to auto-merge; the
   docs gate and the tag stay skipped on this dispatch. Confirm it with
   `gh pr list --head release/v<version>`. On any other result, read the log
   before touching anything: a run that pushed the branch but opened no pull
   request needs `git push origin --delete release/v<version>` before a fresh
   dispatch, and two cuts never race. The freeze starts here: nothing else
   merges to `master` until the tag lands in step 7.

5. Release merge. Watch the release pull request until its checks pass; the
   auto-merge set in step 4 merges it.

   ```sh
   gh pr checks release/v<version> --watch --interval 120
   git fetch origin
   git log -1 --format=%s origin/master
   ```

   Success is every check green followed by a merge: the log line reads
   `chore(release): v<version>` with its pull request number, and that commit
   is the release commit the later steps name. On red, fix forward in a new
   pull request on `master`, never by pushing to the release branch; the
   auto-merge waits for green. When the red comes from a change that touched
   the release inputs (`VERSION`, the generator, or a version-stamped file),
   close the release pull request and dispatch the cut again instead. When
   the auto-merge never engaged, merge by hand after green with
   `gh pr merge --squash release/v<version>`.

6. Audit merge. Read the tree at the release commit, write the sign-off, and
   merge the audit pull request. Its merge is the push the tag workflow waits
   for.

   ```sh
   git fetch origin
   commit=$(git log -1 --format=%H origin/master -- VERSION)
   git log -1 --format=%s "$commit"
   ```

   The subject must read `chore(release): v<version>` with its pull request
   number: that commit is the release commit, so the audit reads that tree
   and no later one. Write [`docs/release-signoff.md`](release-signoff.md)
   in the shape below, with the full 40-character release commit SHA on the
   first line, then the date, the audit ticket, and the scope:

   ```text
   <full release commit SHA>
   audited: <date>
   ticket: #<audit ticket>
   scope: ...
   ```

   Update this page in the same pull request: point the audit line at the top
   to the release commit, the date, the version and the audit ticket, and add
   a row for `<version>` at the bottom of the
   [compatibility table](#compatibility), with the protocol number from
   `R2S_PROTOCOL_VERSION` in `core/include/r2s/r2s.h` at that commit.

   Open the audit pull request, watch its checks, and merge it:

   ```sh
   git switch -c docs/audit-v<version>
   git add docs/release-signoff.md docs/releasing.md <audited files>
   git commit -m "docs: audit the <version> release commit and sign it off"
   git push -u origin HEAD
   gh pr create --base master --title "docs: audit the <version> release commit and sign it off" --body "Audit of the <version> release commit, with the docs sign-off."
   gh pr checks docs/audit-v<version> --watch --interval 120
   gh pr merge --squash docs/audit-v<version>
   ```

7. Tag check. The audit merge runs the docs gate, which checks the links and
   builds the examples on the signed commit, and then tags it; the tag
   starts the publish.

   ```sh
   gh run list --workflow cut-release.yml --limit 1
   gh run watch <run-id> --exit-status
   git fetch origin --tags
   git rev-parse v<version>^{commit}
   gh release view v<version>
   ```

   Success is a green gate and a green tag: the rev-parse prints the signed
   release commit SHA, and the release view lists the Arduino library zip,
   the Python sdist and wheel, the SBOM, and SHA256SUMS. The `release.yml`
   run on the tag must go green too, with the publish job running mint
   through create: follow it with `gh run list --workflow release.yml
   --limit 1`. On red, the first gate line names the refusal: a stale or
   unknown sign-off means re-auditing at the release commit and opening a new
   audit pull request. Never push a tag by hand: a `v<version> already
   tagged` line means the release exists, so verify its assets and stop.

## Supported distros

ros2serial supports the Jazzy and Lyrical ROS distros. Rolling follows best
effort: it builds in CI, and breakage there is fixed when the fix is cheap,
but a green Rolling build is not a release gate.

A distro is dropped when its upstream support ends. The last release that
supported it stays available for one more release, so robots on the old
distro have one cycle to move.

## Cadence

One release per milestone, cut from the tip of `master`. Patch releases come
from the same `master` line when a fix cannot wait for the next milestone.
There are no maintenance branches before 1.0: every fix lands on `master`
and ships in the next release.

## Issues and security response

These are intentions, not an SLA. Issues are triaged within a week on a best
effort basis. A privately reported vulnerability is acknowledged within three
days, with a fix target of 30 days. Report vulnerabilities through private
vulnerability reporting on the repository's Security tab, never as a public
issue; see [SECURITY.md](../SECURITY.md).

## Versions

The wire protocol version is its own integer, `R2S_PROTOCOL_VERSION`,
bumped on any wire-rule change. The packages use semantic versioning with one
version for the whole repository. Before 1.0 a protocol bump may ride in a
minor release; from 1.0 a protocol bump needs a major package version.

## Compatibility

Newest release last: the bottom row is the current pairing; the docs audit
checks it against the protocol version constant in the tree.

| Package | Protocol |
| --- | --- |
| 0.6.0 (first release) | 5 |
| 0.7.0 | 5 |
| 0.8.0 | 5 |

Firmware and host packages from the same release speak the same protocol. A
newer host keeps speaking to older firmware only while the protocol version
matches; a protocol bump needs both sides from a release carrying it.

## Artifacts

Each release ships from its version tag as one GitHub release carrying the
same tag's artifacts (see `.github/workflows/release.yml` and
`scripts/build-release-artifacts.sh`):

- The Arduino library as `ros2serial-arduino-<version>.zip`, installed
  through the IDE's *Sketch > Include Library > Add .ZIP Library*. The
  version equals the repository version. PlatformIO consumes the same
  archive, since it installs Arduino-format libraries, so there is no
  separate PlatformIO package.
- The generator as a Python sdist and wheel, built from `gen/`.

The Arduino library zip, the Python sdist and the wheel each contain
`LICENSE` and `THIRD_PARTY_NOTICES`, the latter covering every bundled
upstream message package. The release also attaches an SPDX SBOM
(`sbom.spdx.json`) naming the release and every bundled upstream message
package with its licence, repository and snapshot commit.
`SHA256SUMS` covers every attached file, and each file, `SHA256SUMS`
included, carries a build provenance attestation from the publish job
([verifying a download](installation.md#verifying-a-release-download)).

Nothing is published elsewhere yet: no ROS apt or buildfarm release (source
installation stays the supported path, see
[Installation](installation.md)), no Arduino Library Manager entry, and no
PyPI upload. When the ROS release happens, it goes out through bloom from
this repository. Bloom releases all packages in the source repository by
default (see the
[first-time release guide](https://docs.ros.org/en/lyrical/Developer-Tools/Build/Releasing/First-Time-Release.html)),
so the rosdistro source entry, which names the repository, needs no change
for a new package: the `ros2serial` umbrella package rides along, installing
`r2s_bridge`, `r2s_gen`, `r2s_arduino`, `r2s_core` and `r2s_cpp` in one apt
install.

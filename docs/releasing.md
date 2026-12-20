# Release policy

Audit: read against the tree at commit `56492f10` on 2026-12-20 for the
0.7.0 release (ticket #1146). The next release starts from a
fresh read.

This page states what each release supports and carries: the ROS distros, the
cadence, the response intentions, the version rule, and the artifacts.

## Cutting a release

The tag is the last step, and the docs gate stands before it. In order:

Before rehearsing, run the preflight: `make release-preflight` prints
`go` with one line per check when the current `master` commit is
releasable, and `no-go` naming the failing check and the command that
fixes it. It reads the nightly result on that commit, the rehearsal
result on that commit, the dry-run version, the isolated build from the
rehearsal, the open pull requests, and the docs sign-off. The exit code
is 0 for go, 1 for no-go, and 2 when the preflight itself cannot run. A
real cut refuses a commit without a green nightly and rehearsal on it
unless the dispatch sets `force`, and the run summary records the force.

1. The maintainer rehearses the publish path from the release branch: `gh workflow run release.yml --ref <branch> -F rehearsal=true`. The rehearsal runs the same gates and the same build a tag run runs, and the publish job starts and stops before minting the App token: no tag is pushed and no release is created. The rehearsal publish job enters no environment, since it spends no credential; the release environment still guards the tag run alone. The publish must reach its rehearsal verdict with the mint, download, checksum, attest and create steps skipped; a skipped publish fails the rehearsal, and the tag waits until the rehearsal is green. The rehearsal is a dispatch input rather than a rehearsal tag on purpose: no ref is pushed, so a rehearsal can never be mistaken for a release, and it runs from any branch.
2. The maintainer dispatches the release cut, which opens a release pull
   request with the version, the changelog and the regenerated files. The
   auto body carries a `docs: not needed` waiver for the version stamps,
   since the docs arrive in the audit pull request.
3. The release pull request merges. No cut workflow runs at this
   point: the gate waits for the audit pull request, because the sign-off
   still names the previous release.
4. The docs audit reads the tree at the release commit and opens an audit
   pull request. Besides the page updates, the audit writes
   [`docs/release-signoff.md`](release-signoff.md): the full 40-character
   release commit SHA on the first line, then the date, the ticket and the
   scope.
5. The audit pull request merges. The tag workflow resolves the signed
   commit, runs the link check and the example builds on that commit, and
   tags it. The release workflow then publishes from the tag.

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

# Release policy

This page states what each release supports and carries: the ROS distros, the
cadence, the response intentions, the version rule, and the artifacts.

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

Newest release last: the bottom row is the current pairing, and a script test
pins it to the protocol version constant in the tree.

| Package | Protocol |
| --- | --- |
| 0.6.0 (first registry release) | 5 |

Firmware and host packages from the same release speak the same protocol. A
newer host keeps speaking to older firmware only while the protocol version
matches; a protocol bump needs both sides from a release carrying it.

## Artifacts

Each release ships from the same tag through every channel:

- The ROS packages through bloom, starting at 0.6.0.
- The Arduino library at 1.0.0-rc through the Arduino Library Manager, from
  the same tag.
- PlatformIO is on hold: no release artifact there yet.

The Arduino library zip, the Python sdist and the wheel each contain
`LICENSE` and `THIRD_PARTY_NOTICES`, the latter covering every bundled
upstream message package. The tag also attaches an SPDX SBOM
(`sbom.spdx.json`) naming the release and every bundled upstream message
package with its licence, repository and snapshot commit.

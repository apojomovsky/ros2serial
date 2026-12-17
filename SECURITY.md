# Security Policy

Report a suspected vulnerability privately so a fix can land before the
details go public. Do not open a public issue for it.

## Reporting a vulnerability

Use [private vulnerability reporting](https://github.com/apojomovsky/ros2serial/security/advisories/new)
on the repository's Security tab. Describe what you found, where it is
and how to reproduce it. The bridge parses untrusted serial bytes and
the generator reads user input, so decoder and parser reports should
name the input bytes or the command that triggers them.

## Supported versions

Security fixes go to the latest release on the
[releases page](https://github.com/apojomovsky/ros2serial/releases)
and to `master`. Older releases are unsupported; upgrade to the latest
release to receive a fix.

## Response

The maintainer acknowledges reports within three days and keeps the
reporter updated until the fix lands. There is no bounty program.
Reporters who want it get credit in the fix.

## Trust model

What the bridge enforces against the device on the cable, and what it
leaves to SROS2, lives in [docs/security.md](docs/security.md).

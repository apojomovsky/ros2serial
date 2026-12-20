#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release gate: no tag without a docs sign-off on the release commit.

The docs audit writes docs/release-signoff.md naming the audited release
commit: the first content line is the full commit SHA, followed by the
date, the ticket and the scope. The cut-release docs-gate job runs this
check: the sign-off must exist, name a commit on master, and the version
at the named commit must equal the version at HEAD, so a stale sign-off
naming the previous release refuses with the reason instead of tagging it
again. A tag that already exists reports a skip, so reruns stay quiet.
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

SHA = re.compile(r'^[0-9a-f]{40}$')


class Refusal(Exception):
    """The gate refuses: the message says what to audit."""


def git(repo: str, *args: str) -> subprocess.CompletedProcess:
    """Run git in the repository without raising."""
    return subprocess.run(['git', '-C', repo, *args], capture_output=True, text=True, check=False)


def named_sha(repo: str) -> str:
    """The commit the sign-off names, or a refusal."""
    try:
        text = (Path(repo) / 'docs' / 'release-signoff.md').read_text(encoding='utf-8')
    except (OSError, UnicodeDecodeError) as exc:
        raise Refusal(
            'docs-signoff: docs/release-signoff.md is missing: '
            f'no audit signed the release commit ({exc})'
        ) from exc
    for line in text.splitlines():
        line = line.strip()
        if line and not line.startswith('#'):
            if not SHA.match(line):
                raise Refusal(
                    f"docs-signoff: docs/release-signoff.md names '{line}', "
                    'which is no full commit SHA: re-audit at the release commit'
                )
            return line
    raise Refusal(
        'docs-signoff: docs/release-signoff.md names no commit: re-audit at the release commit'
    )


def version_at(repo: str, rev: str) -> str:
    """The VERSION at a revision, or a refusal when it carries none."""
    out = git(repo, 'show', f'{rev}:VERSION')
    version = out.stdout.strip()
    if out.returncode != 0 or not version:
        raise Refusal(f'docs-signoff: {rev} carries no VERSION: it is no release commit')
    return version


def resolve(repo: str) -> tuple[str, str, str]:
    """The gate verdict: an action with the release commit and version.

    The action is 'tag' when the sign-off names the release commit, and
    'skip' when that version already has its tag. Anything else raises a
    Refusal naming what the audit must redo.
    """
    sha = named_sha(repo)
    if git(repo, 'cat-file', '-t', sha).stdout.strip() != 'commit':
        raise Refusal(
            f'docs-signoff: docs/release-signoff.md names {sha}, '
            'which is no commit: re-audit at the release commit'
        )
    if git(repo, 'merge-base', '--is-ancestor', sha, 'HEAD').returncode != 0:
        raise Refusal(
            f'docs-signoff: docs/release-signoff.md names {sha}, '
            'which is not on master: re-audit at the release commit'
        )
    named_version = version_at(repo, sha)
    head_version = version_at(repo, 'HEAD')
    if named_version != head_version:
        raise Refusal(
            f'docs-signoff: docs/release-signoff.md names {sha} (version {named_version}), '
            f'but HEAD is version {head_version}: re-audit at the release commit'
        )
    tag = f'v{named_version}'
    if git(repo, 'rev-parse', '-q', '--verify', f'refs/tags/{tag}').returncode == 0:
        return 'skip', sha, named_version
    return 'tag', sha, named_version


def main(argv=None) -> int:
    """Resolve the sign-off and report the action, commit and version."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--repo', default='.')
    parser.add_argument('--github-output', default=None)
    args = parser.parse_args(argv)
    try:
        action, sha, version = resolve(args.repo)
    except Refusal as exc:
        print(exc)
        return 1
    if action == 'skip':
        print(f'docs-signoff: v{version} already tagged: nothing to do')
    else:
        print(f'docs-signoff: {sha} names the release commit (v{version}): ready to tag')
    if args.github_output:
        with open(args.github_output, 'a', encoding='utf-8') as handle:
            handle.write(f'action={action}\ncommit={sha}\nversion={version}\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())

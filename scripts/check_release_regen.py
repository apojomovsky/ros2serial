#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release cut regenerates the stamped files; only the stamp may move.

release.sh stamps the new version and runs `make regen`, then this check
compares every dirty file against HEAD with every version-like number
normalized away. A file that changed beyond its version stamp, or a dirty
file the release does not stage, fails the cut instead of shipping numbers
nobody took. CHANGELOG.md and the capacity digest change at their own
steps, so they stay out of the allowed set and must be clean here.

Usage:
  check_release_regen.py [--repo <dir>] [--staged-list <path>]
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
STAGED_LIST = ROOT / 'scripts' / 'release-files.list'

STAMP = 'R2S-STAMP'
VERSION_LIKE = re.compile(r'\d+\.\d+\.\d+')
LATER_STEPS = {'CHANGELOG.md', 'tools/capacity_measurements.json'}


def staged_paths(path: Path) -> list[str]:
    """The release-files.list entries, without comments and blank lines."""
    return [
        line.strip()
        for line in path.read_text(encoding='utf-8').splitlines()
        if line.strip() and not line.strip().startswith('#')
    ]


def allowed_paths(staged: Path) -> set[str]:
    """The staged files the stamp and the regen may dirty."""
    return set(staged_paths(staged)) - LATER_STEPS


def dirty_files(repo: Path) -> list[str]:
    """The worktree paths that differ from HEAD, in order."""
    out = subprocess.run(
        ['git', '-C', str(repo), 'status', '--porcelain'],
        capture_output=True,
        text=True,
        check=False,
    )
    if out.returncode != 0:
        raise SystemExit(f'release: cannot read the worktree: {out.stderr.strip()}')
    found = []
    for line in out.stdout.splitlines():
        if len(line) > 3:
            found.append(line[3:].strip().strip('"'))
    return sorted(found)


def normalized(text: str) -> str:
    """The text with every version-like number stamped out."""
    return VERSION_LIKE.sub(STAMP, text)


def read_worktree(repo: Path, path: str) -> str:
    """The worktree file with its versions stamped out."""
    try:
        text = (repo / path).read_text(encoding='utf-8')
    except (OSError, UnicodeDecodeError) as exc:
        raise SystemExit(f'release: cannot read {path}: {exc}') from exc
    return normalized(text)


def committed(repo: Path, path: str) -> str | None:
    """The HEAD copy with its versions stamped out, or None if it is new."""
    out = subprocess.run(
        ['git', '-C', str(repo), 'show', f'HEAD:{path}'],
        capture_output=True,
        text=True,
        check=False,
    )
    if out.returncode != 0:
        return None
    return normalized(out.stdout)


def evaluate(repo: Path, allowed: set[str]) -> list[str]:
    """One problem per unexpected dirty file or per change beyond the stamp."""
    problems = []
    for path in dirty_files(repo):
        if path not in allowed:
            problems.append(f'release: {path} is dirty but the release does not stage it')
            continue
        head = committed(repo, path)
        if head is None:
            problems.append(
                f'release: {path} is new since HEAD: '
                'stage it on its own ticket with a Goldens: reason first'
            )
        elif read_worktree(repo, path) != head:
            problems.append(
                f'release: {path} changed beyond its version stamp: '
                'regenerate it on its own ticket with a Goldens: reason first'
            )
    return problems


def main(argv=None) -> int:
    """Check the regen behind the release cut against its version stamp."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--repo', default='.')
    parser.add_argument('--staged-list', default=str(STAGED_LIST))
    args = parser.parse_args(argv)
    repo = Path(args.repo)
    try:
        allowed = allowed_paths(Path(args.staged_list))
    except OSError as exc:
        print(f'release: cannot read {args.staged_list}: {exc}')
        return 2
    try:
        problems = evaluate(repo, allowed)
    except SystemExit as exc:
        print(exc)
        return 2
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())

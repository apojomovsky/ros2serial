#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""A user-visible change brings docs or a reason.

The user-visible surface lives in one file, ci/docs-surface.txt: one path
per line, each named with the reason it counts as user-visible. A pull
request touching a listed path must also touch docs/ or README.md, or its
body must carry a `docs: not needed` line with the reason. The pr-body.yml
docs-surface job runs this check on every pull request event, reading the
script and the surface file from the base commit so a pull request cannot
relax its own check; the takeoff ritual runs the same check from the
working tree, so the two agree except on a pull request that edits the
surface list itself, where the base copy judges.
"""

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

import pr_body_check

ROOT = Path(__file__).resolve().parent.parent
SURFACE = ROOT / 'ci' / 'docs-surface.txt'

MARKER = re.compile(r'docs:\s*not needed\b', re.IGNORECASE)


def read_surface(path: Path) -> list[str]:
    """The listed paths, without comments and blank lines."""
    entries = []
    for line in path.read_text(encoding='utf-8').splitlines():
        entry = line.split('#', 1)[0].strip()
        if entry:
            entries.append(entry.rstrip('/'))
    return entries


def touches(path: str, entry: str) -> bool:
    """Whether a changed path falls under a surface entry."""
    return path == entry or path.startswith(entry + '/')


def surfaced(changed: list[str], entries: list[str]) -> list[str]:
    """The changed paths that touch the user-visible surface, in order."""
    roots = [entry.rstrip('/') for entry in entries]
    return sorted({path for path in changed if any(touches(path, root) for root in roots)})


def docs_updated(changed: list[str]) -> bool:
    """Whether the diff touches the prose the check asks for."""
    return any(path == 'README.md' or path.startswith('docs/') for path in changed)


def marker_reason(body: str) -> str | None:
    """The reason after the marker line, or None without a marker or a reason."""
    prose = pr_body_check._without_code(body)
    lines = prose.splitlines()
    for at, line in enumerate(lines):
        found = MARKER.search(line)
        if not found:
            continue
        same = line[found.end() :].strip(' :.-')
        if same:
            return same
        following = []
        for later in lines[at + 1 :]:
            if not later.strip():
                break
            following.append(later.strip())
        return ' '.join(following) or None
    return None


def marker_present(body: str) -> bool:
    """Whether the body carries the marker, even without a reason."""
    return MARKER.search(pr_body_check._without_code(body)) is not None


def evaluate(changed: list[str], body: str, entries: list[str]) -> list[str]:
    """One problem per surfaced path without docs, or the reasonless marker."""
    hit = surfaced(changed, entries)
    if not hit:
        return []
    if docs_updated(changed):
        return []
    if marker_reason(body or ''):
        return []
    if marker_present(body or ''):
        return ["docs-surface: the 'docs: not needed' line carries no reason"]
    return [
        f'docs-surface: {path} touches user-visible surface with no docs/ or README.md change'
        for path in hit
    ]


def changed_files(repo: str, base: str, head: str) -> list[str]:
    """The paths the pull request changes against its base."""
    out = subprocess.run(
        ['git', '-C', repo, 'diff', '--name-only', f'{base}...{head}'],
        capture_output=True,
        text=True,
        check=False,
    )
    if out.returncode != 0:
        print(f'docs-surface: cannot diff {base}...{head}: {out.stderr.strip()}')
        raise SystemExit(2)
    return [line for line in out.stdout.splitlines() if line]


def read_body(args) -> str:
    """The pull request body from a file, an environment variable, or nothing."""
    if args.body_file:
        try:
            return Path(args.body_file).read_text(encoding='utf-8')
        except (OSError, UnicodeDecodeError) as exc:
            print(f'docs-surface: cannot read {args.body_file}: {exc}')
            raise SystemExit(2) from exc
    if args.env:
        return os.environ.get(args.env, '')
    return ''


def main(argv=None) -> int:
    """Check the diff against the surface file and the pull request body."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--base', default='origin/master')
    parser.add_argument('--head', default='HEAD')
    parser.add_argument('--repo', default='.')
    parser.add_argument('--surface', default=str(SURFACE))
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--body-file')
    group.add_argument('--env')
    args = parser.parse_args(argv)
    try:
        entries = read_surface(Path(args.surface))
    except OSError as exc:
        print(f'docs-surface: cannot read {args.surface}: {exc}')
        return 2
    if not entries:
        print(f'docs-surface: {args.surface} lists no surface')
        return 2
    changed = changed_files(args.repo, args.base, args.head)
    problems = evaluate(changed, read_body(args), entries)
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())

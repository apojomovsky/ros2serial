#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Check a PR body: real newlines always; with --full, also the ritual's sections.

CI (pr-body.yml) runs the newline check on every PR, since a body written with
an inline "\\n" string renders as one line. The takeoff ritual runs --full: a
Closes #N line and a ## Review section. With --base, the check also reads the
diff: a change under gen/tests/golden/ needs a Goldens: line with the reason,
and a change under spec/vectors/ needs a Vectors: line with the reason.

Usage:
  pr_body_check.py [--full] --file <path> [--base <ref> --repo <dir> --head <ref>]
  pr_body_check.py [--full] --env <VAR>    read the body from an environment variable
"""

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

GOLDEN_PREFIX = 'gen/tests/golden/'
VECTOR_PREFIX = 'spec/vectors/'

GOLDENS_MARKER = re.compile(r'goldens:', re.IGNORECASE)
VECTORS_MARKER = re.compile(r'vectors:', re.IGNORECASE)


def _without_code(body: str) -> str:
    body = re.sub(r'^(```|~~~).*?^\1[^\n]*$', '', body, flags=re.S | re.M)
    body = re.sub(r'^(?:    |\t).*$', '', body, flags=re.M)
    return re.sub(r'`[^`\n]*`', '', body)


def marker_reason(body: str, marker: re.Pattern[str]) -> str | None:
    """The reason after the marker line, or None without a marker or a reason."""
    prose = _without_code(body)
    lines = prose.splitlines()
    for at, line in enumerate(lines):
        found = marker.search(line)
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


def marker_present(body: str, marker: re.Pattern[str]) -> bool:
    """Whether the body carries the marker, even without a reason."""
    return marker.search(_without_code(body)) is not None


def touched(changed: list[str], prefix: str) -> list[str]:
    """The changed paths under one directory, in order, without placeholders.

    A directory keeps its .gitkeep only while it is empty, so adding or
    removing one carries no golden or vector of its own.
    """
    return sorted(
        {path for path in changed if path.startswith(prefix) and not path.endswith('/.gitkeep')}
    )


def evaluate_changed(changed: list[str], body: str) -> list[str]:
    """One problem per golden or vector change without its reason line."""
    problems = []
    for prefix, marker, name in (
        (GOLDEN_PREFIX, GOLDENS_MARKER, 'Goldens:'),
        (VECTOR_PREFIX, VECTORS_MARKER, 'Vectors:'),
    ):
        if not touched(changed, prefix):
            continue
        if marker_reason(body or '', marker):
            continue
        if marker_present(body or '', marker):
            problems.append(f"goldens-vectors: the '{name}' line carries no reason")
        else:
            problems.append(
                f'goldens-vectors: {prefix} changed with no {name} reason in the PR body'
            )
    return problems


def changed_files(repo: str, base: str, head: str) -> list[str]:
    """The paths the pull request changes against its base."""
    out = subprocess.run(
        ['git', '-C', repo, 'diff', '--name-only', f'{base}...{head}'],
        capture_output=True,
        text=True,
        check=False,
    )
    if out.returncode != 0:
        raise SystemExit(f'goldens-vectors: cannot diff {base}...{head}: {out.stderr.strip()}')
    return [line for line in out.stdout.splitlines() if line]


def check(body: str, full: bool) -> list[str]:
    problems = []
    prose = _without_code(body)
    if '\\n' in prose or '\\r' in prose:
        problems.append(
            'PR body contains a literal \\n or \\r: write it to a file or a heredoc '
            'with real newlines'
        )
    if full:
        if not re.search(r'\b(?:closes|fixes|resolves) #\d+', body, re.I):
            problems.append('PR body has no Closes #N')
        if not re.search(r'^## Review\b', body, re.M):
            problems.append('PR body has no ## Review section')
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument('--full', action='store_true')
    ap.add_argument('--base', default=None)
    ap.add_argument('--head', default='HEAD')
    ap.add_argument('--repo', default='.')
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--file')
    src.add_argument('--env')
    args = ap.parse_args()
    if args.file:
        try:
            body = Path(args.file).read_text(encoding='utf-8')
        except (OSError, UnicodeDecodeError) as e:
            print(f'PR body file {args.file} cannot be read as UTF-8 text: {e}')
            return 1
    else:
        body = os.environ.get(args.env, '')
    problems = check(body, args.full)
    if args.base:
        try:
            changed = changed_files(args.repo, args.base, args.head)
        except SystemExit as e:
            print(e)
            return 2
        problems += evaluate_changed(changed, body)
    for p in problems:
        print(p)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())

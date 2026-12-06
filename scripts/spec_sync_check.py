#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Pair a spec change with a vector change, for the rules that cross the wire.

Check 8 of the takeoff ritual. A rule in a section whose heading ends in
`(local)` specifies bytes that never appear on the wire, so a test covers it
and a branch that changes only such rules needs no vector. A rule whose text
starts with the `[host]` tag specifies host-side behaviour with no wire
effect, such as a drop that sends nothing, so tests cover it the same way.
Every other rule crosses the wire, and a change to one comes with a change
under spec/vectors. A new rule without the tag and outside a local section is
treated as crossing the wire.
The other way round, a branch that changes only vectors needs no spec change
when every rule ID its vectors cover is already defined: new vectors for old
rules are the seed tickets' daily work. A vector naming an unknown rule fails.

Usage: spec_sync_check.py --base origin/master
Prints one line per problem and exits 1 while any remain.
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

SPEC = 'spec/protocol.md'
VECTORS = 'spec/vectors/'
MARKER = '(local)'
HOST_TAG = '[host]'
RULE = re.compile(r'^\s*- \[([A-Z]{2,4}-\d+)\] (.*)$')
HEADING = re.compile(r'^(#{1,6})\s+(.*\S)\s*$')
EXEMPT = ' (only [host] rules and (local) sections are exempt)'


def _host_tagged(body: str) -> bool:
    """Whether a rule body carries the host-side tag up front."""
    return body == HOST_TAG or body.startswith(HOST_TAG + ' ')


def _rules(text: str) -> dict[str, tuple[bool, str]]:
    """Every rule in document order, with whether it stays off the wire."""
    rules: dict[str, tuple[bool, str]] = {}
    stack: list[tuple[int, bool]] = []
    for line in text.splitlines():
        heading = HEADING.match(line)
        if heading:
            level, title = len(heading.group(1)), heading.group(2)
            while stack and stack[-1][0] >= level:
                stack.pop()
            local = (stack[-1][1] if stack else False) or title.endswith(MARKER)
            stack.append((level, local))
            continue
        rule = RULE.match(line)
        if rule:
            body = rule.group(2)
            off_wire = (stack[-1][1] if stack else False) or _host_tagged(body)
            rules[rule.group(1)] = (off_wire, body)
    return rules


def _show(root: Path, ref: str) -> str | None:
    result = subprocess.run(['git', 'show', f'{ref}:{SPEC}'], cwd=root, capture_output=True)
    if result.returncode != 0:
        return ''
    try:
        return result.stdout.decode('utf-8')
    except UnicodeDecodeError:
        return None


def _changed(root: Path, base: str) -> list[str]:
    result = subprocess.run(
        ['git', 'diff', '--name-only', f'{base}...HEAD'], cwd=root, capture_output=True, text=True
    )
    if result.returncode != 0:
        raise SystemExit(f'spec sync: cannot compare {base} with HEAD: {result.stderr.strip()}')
    return [line for line in result.stdout.splitlines() if line]


def _unknown_covers(root: Path, changed: list[str]) -> list[str]:
    """Rule IDs the changed vectors cover that the branch's spec does not define.

    A changed vector whose covers cannot be read names nothing checkable, so
    its path stands in for the unknown ID. A deleted vector names nothing.
    """
    import yaml

    try:
        defined = set(_rules((root / SPEC).read_text(encoding='utf-8')))
    except (OSError, UnicodeDecodeError):
        return [SPEC]
    unknown = []
    for path in changed:
        if not path.startswith(VECTORS) or path.endswith('/.gitkeep'):
            continue
        if not path.endswith('.yaml'):
            unknown.append(path)
            continue
        try:
            doc = yaml.safe_load((root / path).read_text(encoding='utf-8'))
        except FileNotFoundError:
            # A deleted vector names nothing.
            continue
        except (OSError, UnicodeDecodeError, yaml.YAMLError):
            unknown.append(path)
            continue
        covers = doc.get('covers') if isinstance(doc, dict) else None
        if not isinstance(covers, list) or not all(isinstance(rule, str) for rule in covers):
            unknown.append(path)
            continue
        unknown += [rule for rule in covers if rule not in defined]
    return sorted(set(unknown))


def check(root: Path, base: str) -> list[str]:
    changed = _changed(root, base)
    spec_changed = SPEC in changed
    # A .gitkeep carries no vector, so adding or removing one changes none.
    vectors_changed = any(
        path.startswith(VECTORS) and not path.endswith('/.gitkeep') for path in changed
    )
    problems = []
    if spec_changed and not vectors_changed:
        try:
            new_text: str | None = (root / SPEC).read_text(encoding='utf-8')
        except (OSError, UnicodeDecodeError):
            new_text = None
        old_text = _show(root, base)
        if new_text is None or old_text is None:
            # An unreadable spec names itself, as unreadable vectors do.
            problems.append(
                f'{SPEC} changed without spec/vectors changes: {SPEC} crosses the wire{EXEMPT}'
            )
        else:
            old = _rules(old_text)
            new = _rules(new_text)
            # A rule that is added, removed, reworded or moved between sections is
            # a change; only the wire ones need a vector to show them.
            wire = [rule for rule, entry in new.items() if not entry[0] and old.get(rule) != entry]
            wire += [
                rule
                for rule, entry in old.items()
                if not entry[0] and (rule not in new or new[rule][0])
            ]
            if wire:
                problems.append(
                    f'{SPEC} changed without spec/vectors changes: '
                    f'{", ".join(wire)} crosses the wire{EXEMPT}'
                )

    if vectors_changed and not spec_changed:
        unknown = _unknown_covers(root, changed)
        if unknown:
            problems.append(
                f'spec/vectors changed without {SPEC} changes: {", ".join(unknown)} names no rule'
            )
    if spec_changed and vectors_changed:
        try:
            head_text: str | None = (root / SPEC).read_text(encoding='utf-8')
        except (OSError, UnicodeDecodeError):
            head_text = None
        if head_text is None or _show(root, base) is None:
            # A paired change proves nothing when either side cannot be read.
            problems.append(f'{SPEC} changed with spec/vectors changes: {SPEC} is unreadable')

    return problems


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument('--base', default='origin/master')
    args = ap.parse_args()
    problems = check(Path.cwd(), args.base)
    for p in problems:
        print(p)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())

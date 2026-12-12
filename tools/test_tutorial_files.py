# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The tutorial page prints its files byte for byte.

A line `<!-- tutorial-file: <repo-relative path> -->` directly above a
fenced block claims the block holds that file exactly, so a reader who
copies the page gets the file the build proves. The check fails when the
marker names no file, when the fence is missing, and when one byte
differs, in either direction. The page keeps at least one such block, so
the contract cannot rot away unnoticed.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PAGE = ROOT / 'docs' / 'tutorial.md'
MARKER = re.compile(r'^ {0,3}<!-- tutorial-file: ([A-Za-z0-9_./-]+) -->$')
FENCE = re.compile(r'^ {0,3}```([A-Za-z0-9+#-]*)[ \t]*$')


def claimed_blocks():
    """Every (line, path, text) triple the page marks as a file."""
    lines = PAGE.read_text(encoding='utf-8').splitlines()
    found = []
    i = 0
    while i < len(lines):
        match = MARKER.match(lines[i])
        if match is None:
            i += 1
            continue
        at, rel = i + 1, match.group(1)
        assert i + 1 < len(lines) and FENCE.match(lines[i + 1]), (
            f'docs/tutorial.md:{at}: the marker naming {rel} sits above no fence'
        )
        indent = len(lines[i + 1]) - len(lines[i + 1].lstrip(' '))
        body = []
        i += 2
        while i < len(lines) and not FENCE.match(lines[i]):
            body.append(lines[i][indent:])
            i += 1
        assert i < len(lines), f'docs/tutorial.md:{at}: the fence naming {rel} never closes'
        i += 1
        found.append((at, rel, '\n'.join(body) + '\n'))
    return found


def test_the_tutorial_names_its_files():
    assert PAGE.is_file(), 'docs/tutorial.md is missing'
    assert claimed_blocks(), 'docs/tutorial.md marks no file block'


def test_every_claimed_block_matches_its_file():
    assert PAGE.is_file(), 'docs/tutorial.md is missing'
    for at, rel, text in claimed_blocks():
        target = ROOT / rel
        assert target.is_file(), f'docs/tutorial.md:{at}: {rel} names no file'
        assert target.read_text(encoding='utf-8') == text, (
            f'docs/tutorial.md:{at}: the block differs from {rel}'
        )


def main():
    """Check the page's file blocks; scripts/check-tutorial.sh runs this."""
    test_the_tutorial_names_its_files()
    test_every_claimed_block_matches_its_file()


def test_the_emulator_check_enforces_file_exactness():
    """The harness check runs this file, so a page-only edit still checks it.

    A page-only change selects the readme job, not the scripts job, so a
    block that rots here must fail there rather than wait for another suite.
    """
    check = ROOT / 'scripts' / 'check-tutorial.sh'
    assert 'test_tutorial_files.py' in check.read_text(encoding='utf-8'), (
        'scripts/check-tutorial.sh never runs tools/test_tutorial_files.py'
    )


if __name__ == '__main__':
    main()

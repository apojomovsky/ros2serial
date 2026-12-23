# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The C901 and PLR0915 gate over the whole tree.

The root ruff configuration selects both rules. A function that already
broke them carries a `# noqa` on its def line, which is the baseline: a new
violation anywhere fails the gate, and a baseline entry that no longer
violates fails here, so the baseline can only shrink.
"""

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import tomllib

ROOT = Path(__file__).resolve().parent.parent
RULES = ('C901', 'PLR0915')
NOQA = re.compile(r'#\s*noqa:\s*([A-Z0-9, ]+)')


def _ruff(*args: str) -> list[dict]:
    """Run ruff from the checkout root and return its JSON findings."""
    if shutil.which('ruff'):
        cmd = ['ruff']
    elif (
        subprocess.run(
            [sys.executable, '-m', 'ruff', '--version'], capture_output=True, check=False
        ).returncode
        == 0
    ):
        cmd = [sys.executable, '-m', 'ruff']
    else:
        pytest.fail(
            'ruff is missing: the complexity gate needs the ruff pinned in ci/versions.env'
        )
    out = subprocess.run(
        [*cmd, 'check', '--no-cache', '--output-format', 'json', *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    return json.loads(out.stdout)


def _baseline() -> set[tuple[str, int, str]]:
    """Return every (file, line, code) a def-line noqa suppresses for the two rules."""
    tracked = subprocess.run(
        ['git', 'ls-files', '*.py'], cwd=ROOT, capture_output=True, text=True, check=True
    ).stdout.split()
    entries = set()
    for name in tracked:
        lines = (ROOT / name).read_text(encoding='utf-8').splitlines()
        for row, line in enumerate(lines, start=1):
            match = NOQA.search(line)
            if match:
                for code in re.findall(r'[A-Z]+[0-9]+', match.group(1)):
                    if code in RULES:
                        entries.add((name, row, code))
    return entries


def test_root_config_selects_the_complexity_rules():
    """The root configuration enables both rules for every directory."""
    root = tomllib.loads((ROOT / 'pyproject.toml').read_text(encoding='utf-8'))
    assert set(RULES) <= set(root['tool']['ruff']['lint']['select'])


def test_no_unbaselined_violation_anywhere():
    """Every function over the limits is on the baseline, so a new one fails."""
    found = [
        f'{Path(f["filename"]).relative_to(ROOT)}:{f["location"]["row"]} {f["code"]}'
        for f in _ruff('--select', ','.join(RULES), '.')
    ]
    assert not found, 'new C901 or PLR0915 violations:\n' + '\n'.join(found)


def test_every_baseline_entry_still_violates():
    """A noqa for C901 or PLR0915 that no longer suppresses anything is deleted."""
    live = {
        (str(Path(f['filename']).relative_to(ROOT)), f['location']['row'], f['code'])
        for f in _ruff('--ignore-noqa', '--select', ','.join(RULES), '.')
    }
    stale = sorted(_baseline() - live)
    assert not stale, 'stale baseline entries:\n' + '\n'.join(
        f'{name}:{row} {code}' for name, row, code in stale
    )

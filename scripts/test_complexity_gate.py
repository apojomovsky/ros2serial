# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The C901 and PLR0915 gate over the whole tree.

The root ruff configuration selects both rules. A function that already
broke them carries a `# noqa` on its def line, which is the baseline: a new
violation anywhere fails the gate, and a baseline entry that no longer
violates fails here, so the baseline can only shrink.
"""

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import tomllib

ROOT = Path(__file__).resolve().parent.parent
RULES = ('C901', 'PLR0915')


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
        pytest.skip('ruff is not installed')
    out = subprocess.run(
        [*cmd, 'check', '--no-cache', '--output-format', 'json', *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    return json.loads(out.stdout)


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
    stale = [
        f'{Path(f["filename"]).relative_to(ROOT)}:{f["location"]["row"]} {f["message"]}'
        for f in _ruff('--select', 'RUF100,' + ','.join(RULES), '.')
        if f['code'] == 'RUF100' and any(rule in f['message'] for rule in RULES)
    ]
    assert not stale, 'stale baseline entries:\n' + '\n'.join(stale)

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The composite actions' shells stay under the warning gate.

`scripts/action-shellcheck.sh` extracts each composite action's run
blocks and shellchecks them at warning severity, since actionlint only
reads workflows. The fixture action assigns a variable it never uses,
which shellcheck reports at warning severity, so the gate must fail on
it.
"""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

FIXTURE = """\
name: probe
description: probe
runs:
  using: composite
  steps:
    - shell: bash
      run: |
        unused=1
"""


def run_gate(extra: Path) -> subprocess.CompletedProcess:
    env = {
        'PATH': '/usr/local/bin:/usr/bin:/bin',
        'HOME': str(extra.parent),
    }
    return subprocess.run(
        ['bash', str(ROOT / 'scripts' / 'action-shellcheck.sh'), str(extra)],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
    )


def test_unused_variable_fails_the_gate(tmp_path: Path):
    fixture = tmp_path / 'action.yml'
    fixture.write_text(FIXTURE)
    done = run_gate(fixture)

    assert done.returncode != 0, done.stdout + done.stderr
    assert 'SC2034' in done.stdout + done.stderr, done.stdout + done.stderr


def test_the_gate_covers_the_composite_actions():
    """The gate defaults to the composite actions at warning severity."""
    text = (ROOT / 'scripts' / 'action-shellcheck.sh').read_text()
    assert '.github/actions/*/action.yml' in text
    assert '-S warning' in text


def test_the_gate_passes_the_tree_action():
    """The checked-in composite action is warning-clean."""
    done = run_gate(ROOT / '.github' / 'actions' / 'dev-image' / 'action.yml')

    assert done.returncode == 0, done.stdout + done.stderr

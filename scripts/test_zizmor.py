# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The zizmor gate audits workflows and composite actions.

`scripts/zizmor.sh` runs the pinned zizmor over `.github/` and fails on
medium findings and above. The fixture is a workflow with an injected
expression in a `run:` block, which the template-injection audit reports
at high severity, so the gate must fail on it.
"""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

FIXTURE = """\
name: probe
on: push
jobs:
  probe:
    runs-on: ubuntu-latest
    steps:
      - run: echo "${{ github.event.issue.title }}"
"""


def run_gate(extra: Path) -> subprocess.CompletedProcess:
    env = {
        'PATH': '/usr/local/bin:/usr/bin:/bin',
        'HOME': str(extra.parent),
    }
    return subprocess.run(
        ['bash', str(ROOT / 'scripts' / 'zizmor.sh'), str(extra)],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
    )


def test_injected_expression_fails_the_gate(tmp_path: Path):
    fixture = tmp_path / 'probe.yml'
    fixture.write_text(FIXTURE)
    done = run_gate(fixture)

    assert done.returncode != 0, done.stdout + done.stderr
    assert 'template-injection' in done.stdout + done.stderr, done.stdout + done.stderr


def test_the_gate_covers_the_tree():
    """The gate defaults to `.github`, which holds workflows and actions."""
    lines = (ROOT / 'scripts' / 'zizmor.sh').read_text().splitlines()
    assert 'paths=(.github)' in ''.join(lines) or 'paths=(.github)' in '\n'.join(lines)
    assert '--min-severity medium' in '\n'.join(lines)

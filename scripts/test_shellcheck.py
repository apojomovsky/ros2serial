# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The shellcheck gate lints the shell sources.

`scripts/shellcheck.sh` runs the pinned shellcheck at warning severity
over the tracked shells under `scripts/`, `tests/`, `ports/` and
`.githooks/`. The fixture is a shell with a warning-level finding, so the
gate must fail on it.
"""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

FIXTURE = """\
#!/usr/bin/env bash
set -uo pipefail
cp -r src dst
"""


def run_gate(extra: Path) -> subprocess.CompletedProcess:
    env = {
        'PATH': '/usr/local/bin:/usr/bin:/bin',
        'HOME': str(extra.parent),
    }
    return subprocess.run(
        ['bash', str(ROOT / 'scripts' / 'shellcheck.sh'), str(extra)],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
    )


def test_warning_finding_fails_the_gate(tmp_path: Path):
    fixture = tmp_path / 'probe.sh'
    fixture.write_text(FIXTURE)
    done = run_gate(fixture)

    assert done.returncode != 0, done.stdout + done.stderr
    assert 'SC2336' in done.stdout + done.stderr, done.stdout + done.stderr


def test_the_gate_covers_the_shell_scopes():
    """The gate defaults to the four shell scopes the ticket names."""
    text = (ROOT / 'scripts' / 'shellcheck.sh').read_text()
    for scope in ('scripts/*.sh', 'tests/**/*.sh', 'ports/**/*.sh', '.githooks/*'):
        assert scope in text, scope
    assert '-S warning' in text

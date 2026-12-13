# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Plain colcon test selects pytest for r2s_gen, the way the farm runs it.

The farm runs `colcon test` with no `--python-testing` flag, so colcon picks
its runner from the package metadata: pytest only when setup.py names pytest
in a test extra, else `python -m unittest`, which collects zero of the
generator's pytest-style tests and fails the package with exit code 5
(#1003). This replays that farm-like selection in a throwaway workspace with
collection only, so it stays fast while the farm job runs the full suite.
"""

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent

COLCON_TIMEOUT_SECONDS = 600


def run(command, cwd, env, timeout=COLCON_TIMEOUT_SECONDS):
    """Run one colcon command, keeping everything it prints."""
    return subprocess.run(
        command, cwd=cwd, capture_output=True, text=True, env=env, timeout=timeout
    )


def workspace(command, tmp_path, *extra):
    """One farm-like colcon command for r2s_gen in a throwaway workspace."""
    workspace_dir = tmp_path / 'farm-selection'
    # Colcon runs under this same interpreter, the way the farm's single
    # Python runs both: the dev image splits them (colcon's shebang is the
    # system Python, the pinned test tools live in a venv), so a bare
    # `colcon` would test with an interpreter missing those tools.
    # --log-base is a global option ahead of the verb, and it must also
    # precede the trailing extras: --pytest-args takes the rest of the
    # line, so anything after it would reach pytest instead.
    args = [sys.executable, shutil.which('colcon')]
    if command == 'test':
        args += ['--log-base', str(workspace_dir / 'log')]
    args += [
        command,
        '--base-paths',
        'gen',
        '--build-base',
        str(workspace_dir / 'build'),
        '--install-base',
        str(workspace_dir / 'install'),
    ]
    args += [
        '--packages-select',
        'r2s_gen',
        '--event-handlers',
        'console_direct+',
        *extra,
    ]
    return run(args, cwd=ROOT, env=dict(os.environ))


def collected(output):
    """The collected test count pytest reports, or None when it ran nothing."""
    counts = re.findall(r'^gen/tests/\S+: (\d+)$', output, re.MULTILINE)
    if counts:
        return sum(int(count) for count in counts)
    match = re.search(r'(\d+) tests? collected', output)
    return int(match.group(1)) if match else None


@pytest.mark.skipif(shutil.which('colcon') is None, reason='colcon is not installed')
def test_plain_colcon_test_collects_gen_tests_through_pytest(tmp_path):
    built = workspace('build', tmp_path)
    assert built.returncode == 0, built.stdout + built.stderr
    assert 'did not match' not in built.stdout + built.stderr, (
        'gen/setup.py must name only licence files that exist beside it, or '
        'setuptools warns that the pattern matched nothing (#1003)'
    )
    tested = workspace(
        'test',
        tmp_path,
        '--return-code-on-test-failure',
        '--pytest-args',
        '--collect-only',
        '-q',
    )
    output = tested.stdout + tested.stderr
    assert tested.returncode == 0, (
        'plain colcon test ran no pytest collection for r2s_gen:\n' + output[-4000:]
    )
    count = collected(output)
    assert count is not None and count > 0, (
        'plain colcon test collected no tests for r2s_gen:\n' + output[-4000:]
    )

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The mypy gate type-checks the annotated generator.

`scripts/mypy.sh` runs the pinned mypy over `gen/r2s_gen` as part of the
LINT section, so an annotation lie fails the suite the same way a ruff
finding does. These tests pin the version, wire the section, and prove a
wrong return type fails the gate.
"""

import os
import re
import subprocess
from pathlib import Path

from repo_fixtures import pinned

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'mypy.sh'
VERSIONS = ROOT / 'ci' / 'versions.env'
LOCK = ROOT / 'ci' / 'requirements-dev.lock'

WRONG_RETURN = """\
def handle() -> int:
    return 'not an int'
"""


def lock_record(name: str) -> str:
    """The full pip record the lock file holds for one package."""
    text = LOCK.read_text(encoding='utf-8')
    match = re.search(rf'^{re.escape(name)}==[^\n]*(?:\n    [^\n]*)*', text, re.M)
    assert match, f'{LOCK} names no {name}'
    return match.group(0)


def test_the_mypy_version_is_pinned_in_versions_env():
    assert pinned(VERSIONS, 'MYPY_VERSION').count('.') == 2


def test_the_gate_checks_the_pinned_mypy_version():
    text = SCRIPT.read_text(encoding='utf-8')
    assert 'MYPY_VERSION' in text
    assert 'ci/versions.env' in text
    assert 'mypy --version' in text


def test_the_lock_tracks_the_mypy_pin():
    record = lock_record('mypy')
    assert f'mypy=={pinned(VERSIONS, "MYPY_VERSION")}' in record
    assert '--hash=sha256:' in record


def test_the_lint_section_runs_mypy_on_the_generator():
    text = (ROOT / 'scripts' / 'ci-test.sh').read_text(encoding='utf-8')
    lint = text.split('if wants LINT', 1)[1].split('if wants COMMITS', 1)[0]
    assert 'mypy' in lint, 'the LINT section names no mypy gate'
    assert 'scripts/mypy.sh' in text


def test_the_gate_checks_the_generator_package():
    text = SCRIPT.read_text(encoding='utf-8')
    assert 'gen/r2s_gen' in text
    assert 'R2S_MYPY_EXTRA' in text


def run_gate(extra: Path, tmp_path: Path) -> subprocess.CompletedProcess:
    env = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
    env.update(
        {
            'HOME': str(tmp_path),
            'R2S_BUILD_DIR': str(tmp_path / 'build'),
            'R2S_MYPY_EXTRA': str(extra),
        }
    )
    return subprocess.run(['bash', str(SCRIPT)], cwd=ROOT, capture_output=True, text=True, env=env)


def test_a_wrong_return_fails_the_gate(tmp_path: Path):
    fixture = tmp_path / 'wrong_return.py'
    fixture.write_text(WRONG_RETURN, encoding='utf-8')
    done = run_gate(fixture, tmp_path)

    assert done.returncode != 0, done.stdout + done.stderr
    assert 'Incompatible return value' in done.stdout + done.stderr
    assert fixture.name in done.stdout + done.stderr

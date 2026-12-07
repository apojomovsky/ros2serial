# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The core configure step names one pinned interpreter.

`scripts/r2s-python.sh` decides which Python configures the core, and
`scripts/core-test.sh` passes it as `-DPython3_EXECUTABLE`, so a host with a
newer interpreter without the project's modules still configures.
"""

import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
HELPER = ROOT / 'scripts' / 'r2s-python.sh'
CORE_TEST = ROOT / 'scripts' / 'core-test.sh'
HOOK = ROOT / '.githooks' / 'pre-commit'


def run_helper(env):
    """Run the helper, returning its chosen interpreter path."""
    proc = subprocess.run(['bash', str(HELPER)], capture_output=True, text=True, env=env, cwd=ROOT)
    assert proc.returncode == 0, proc.stderr
    return proc.stdout.strip()


@pytest.fixture()
def shadowed_env(tmp_path):
    """A PATH with a yaml-less stub python3 ahead of the real one.

    The stub delegates to the real interpreter with a broken `yaml` on
    PYTHONPATH, which is how a newer user-installed Python without the
    project's modules shows up to the build.
    """
    real = shutil.which('python3')
    assert real is not None, 'no python3 on PATH to shadow'
    subprocess.run([real, '-c', 'import yaml'], check=True)
    stubbin = tmp_path / 'stubbin'
    stubbin.mkdir()
    noyaml = tmp_path / 'noyaml'
    noyaml.mkdir()
    (noyaml / 'yaml.py').write_text(
        'raise ImportError("stub interpreter ships no yaml")\n', encoding='utf-8'
    )
    stub = stubbin / 'python3'
    stub.write_text(
        f'#!/usr/bin/env bash\nexport PYTHONPATH="{noyaml}"\nexec "{real}" "$@"\n',
        encoding='utf-8',
    )
    stub.chmod(0o755)
    env = dict(os.environ)
    env['PATH'] = str(stubbin) + os.pathsep + env.get('PATH', '')
    return env


def test_core_configure_names_its_interpreter():
    text = CORE_TEST.read_text(encoding='utf-8')
    assert 'Python3_EXECUTABLE' in text
    assert 'r2s-python' in text


def test_pre_commit_hook_pins_the_interpreter():
    text = HOOK.read_text(encoding='utf-8')
    assert 'r2s-python' in text
    assert 'R2S_PYTHON_EXECUTABLE' in text


def test_explicit_override_wins():
    env = dict(os.environ, R2S_PYTHON_EXECUTABLE='/opt/custom/python3')
    assert run_helper(env) == '/opt/custom/python3'


def test_helper_skips_an_interpreter_without_yaml(shadowed_env):
    chosen = run_helper(shadowed_env)
    assert 'stubbin' not in chosen
    subprocess.run([chosen, '-c', 'import yaml'], check=True)


def test_pinned_configure_survives_a_newer_interpreter_without_yaml(shadowed_env, tmp_path):
    pinned = run_helper(shadowed_env)
    build = tmp_path / 'core-build'
    proc = subprocess.run(
        [
            'cmake',
            '-S',
            'core',
            '-B',
            str(build),
            '-G',
            'Ninja',
            f'-DPython3_EXECUTABLE={pinned}',
        ],
        cwd=ROOT,
        env=shadowed_env,
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr


def test_helper_fails_loudly_without_a_usable_interpreter(tmp_path):
    bash = shutil.which('bash')
    assert bash is not None, 'no bash on PATH to run the helper'
    stubbin = tmp_path / 'stubbin'
    stubbin.mkdir()
    stub = stubbin / 'python3'
    stub.write_text('#!/usr/bin/env bash\nexit 1\n', encoding='utf-8')
    stub.chmod(0o755)
    proc = subprocess.run(
        [bash, str(HELPER)],
        capture_output=True,
        text=True,
        env={'PATH': str(stubbin)},
        cwd=ROOT,
    )
    assert proc.returncode != 0
    assert 'R2S_PYTHON_EXECUTABLE' in proc.stderr

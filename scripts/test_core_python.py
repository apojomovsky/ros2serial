# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The core and C++ configures name one pinned interpreter.

`scripts/r2s-python.sh` decides which Python configures them, and the test
scripts pass it as `-DPython3_EXECUTABLE`, so a host with a newer
interpreter without the project's modules still configures.
"""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
HELPER = ROOT / 'scripts' / 'r2s-python.sh'
HOOK = ROOT / '.githooks' / 'pre-commit'
CONFIGURES = (ROOT / 'scripts' / 'core-test.sh', ROOT / 'scripts' / 'cpp-test.sh')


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
    # The fixture holds only if plain PATH order would pick the stub: the
    # first python3 must lack yaml, or the passing configure below proves
    # nothing about shadowing.
    first = shutil.which('python3', path=env['PATH'])
    assert first == str(stub), first
    assert subprocess.run([first, '-c', 'import yaml']).returncode != 0
    return env


def test_configures_name_their_interpreter():
    for script in CONFIGURES:
        text = script.read_text(encoding='utf-8')
        assert 'Python3_EXECUTABLE' in text, script
        assert 'r2s-python' in text, script


def test_pre_commit_hook_pins_the_interpreter():
    text = HOOK.read_text(encoding='utf-8')
    assert 'r2s-python' in text
    assert 'R2S_PYTHON_EXECUTABLE' in text
    # The host branch resolves it; the docker branch runs in the image,
    # which resolves its own.
    assert text.index('command -v cmake') < text.index('r2s-python')


def test_explicit_override_wins():
    env = dict(os.environ, R2S_PYTHON_EXECUTABLE=sys.executable)
    assert run_helper(env) == sys.executable


def test_stated_but_missing_interpreter_fails_loudly(tmp_path):
    missing = tmp_path / 'no-such-python'
    env = dict(os.environ, R2S_PYTHON_EXECUTABLE=str(missing))
    proc = subprocess.run(['bash', str(HELPER)], capture_output=True, text=True, env=env, cwd=ROOT)
    assert proc.returncode != 0
    assert 'R2S_PYTHON_EXECUTABLE' in proc.stderr


def test_helper_skips_an_interpreter_without_yaml(shadowed_env):
    chosen = run_helper(shadowed_env)
    assert 'stubbin' not in chosen
    subprocess.run([chosen, '-c', 'import yaml'], check=True)


def test_pinned_build_survives_a_newer_interpreter_without_yaml(shadowed_env, tmp_path):
    # Through the real entry point, not a hand-built cmake line, so the
    # helper-to-configure wiring is what passes.
    env = dict(shadowed_env, R2S_BUILD_DIR=str(tmp_path / 'b'))
    proc = subprocess.run(
        ['bash', str(ROOT / 'scripts' / 'core-test.sh'), '--build-only', 'gcc'],
        cwd=ROOT,
        env=env,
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

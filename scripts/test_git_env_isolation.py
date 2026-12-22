# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Tests that make throwaway repos must never reach the repository running them.

Git exports GIT_DIR, GIT_INDEX_FILE and the like to hooks, so a suite run by
the pre-push hook inherits them; every git call in a test would then act on
the real repository instead of the test's temporary one.
"""

import os
import subprocess
import sys
from pathlib import Path

from repo_fixtures import git
from repo_fixtures import init_repo

ROOT = Path(__file__).resolve().parent.parent


def leaky_env(tmp_path: Path) -> dict[str, str]:
    decoy = tmp_path / 'decoy'
    subprocess.run(['git', 'init', '-q', str(decoy)], check=True)
    env = dict(os.environ)
    env.update(
        {
            'GIT_DIR': str(decoy / '.git'),
            'GIT_WORK_TREE': str(decoy),
            'GIT_INDEX_FILE': str(decoy / 'idx'),
        }
    )
    return env


def test_this_process_has_no_local_git_variables():
    assert [v for v in ('GIT_DIR', 'GIT_WORK_TREE', 'GIT_INDEX_FILE') if v in os.environ] == []


def test_pytest_runs_without_the_callers_git_environment(tmp_path):
    node = f'{Path(__file__).name}::test_this_process_has_no_local_git_variables'
    result = subprocess.run(
        [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', node],
        cwd=Path(__file__).parent,
        env=leaky_env(tmp_path),
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_the_shared_helper_clears_every_local_git_variable(tmp_path):
    script = f'source {ROOT / "scripts/clean-git-env.sh"}; env'
    out = subprocess.run(
        ['bash', '-c', script], env=leaky_env(tmp_path), capture_output=True, text=True
    ).stdout
    assert [v for v in ('GIT_DIR=', 'GIT_WORK_TREE=', 'GIT_INDEX_FILE=') if v in out] == []


def test_the_suite_and_the_pre_push_hook_use_the_helper():
    for path in ('scripts/ci-test.sh', '.githooks/pre-push'):
        assert 'clean-git-env.sh' in (ROOT / path).read_text(), path


def test_the_shared_git_helper_ignores_a_leaky_environment(tmp_path, monkeypatch):
    """The shared helper scrubs the GIT_* variables a hook would export."""
    for var, value in leaky_env(tmp_path).items():
        if var.startswith('GIT_'):
            monkeypatch.setenv(var, value)
    repo = init_repo(tmp_path / 'repo')
    git(repo, 'commit', '-q', '--allow-empty', '-m', 'test(ci): probe')
    assert git(repo, 'log', '--format=%s').stdout.strip() == 'test(ci): probe'

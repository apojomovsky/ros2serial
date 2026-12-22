# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""A golden or vector change without its reason line fails the check."""

import subprocess
from pathlib import Path

import golden_vector_check
import pr_body_check
from repo_fixtures import git
from repo_fixtures import init_repo

GOOD = 'Closes #1\n\nThe change, and why.\n\n## Review\n\nNo findings.\n'


def test_a_diff_without_goldens_or_vectors_passes():
    changed = ['core/src/session.c', 'spec/protocol.md']
    assert pr_body_check.evaluate_changed(changed, GOOD) == []


def test_a_golden_diff_without_a_reason_fails():
    changed = ['gen/tests/golden/types/float32.h']
    found = pr_body_check.evaluate_changed(changed, GOOD)
    assert len(found) == 1


def test_a_golden_diff_with_a_reason_passes():
    changed = ['gen/tests/golden/types/float32.h']
    body = GOOD + '\nGoldens: regenerated for the new bound.\n'
    assert pr_body_check.evaluate_changed(changed, body) == []


def test_a_vector_diff_without_a_reason_fails():
    changed = ['spec/vectors/crc/basic.yaml']
    found = pr_body_check.evaluate_changed(changed, GOOD)
    assert len(found) == 1


def _repo(tmp_path: Path) -> Path:
    repo = init_repo(tmp_path / 'repo')
    golden = repo / 'gen' / 'tests' / 'golden' / 'types'
    golden.mkdir(parents=True)
    (golden / 'float32.h').write_text('/* golden */\n', encoding='utf-8')
    git(repo, 'add', '-A')
    git(repo, 'commit', '-q', '-m', 'test(ci): fixture')
    return repo


def _run(repo: Path, *args: str, body: str = '') -> subprocess.CompletedProcess:
    cmd = ['python3', str(Path(golden_vector_check.__file__)), *args]
    env = {'PATH': '/usr/bin:/bin', 'PR_BODY_TEXT': body}
    return subprocess.run(cmd, cwd=repo, capture_output=True, text=True, env=env)


def test_the_script_passes_a_tree_without_golden_changes(tmp_path: Path):
    repo = _repo(tmp_path)
    (repo / 'core').mkdir()
    (repo / 'core' / 'x.c').write_text('/* change */\n', encoding='utf-8')
    git(repo, 'add', '-A')
    git(repo, 'commit', '-q', '-m', 'test(ci): change')
    result = _run(repo, '--base', 'HEAD~1')
    assert result.returncode == 0, result.stdout + result.stderr


def test_the_script_fails_a_golden_change_without_a_reason(tmp_path: Path):
    repo = _repo(tmp_path)
    golden = repo / 'gen' / 'tests' / 'golden' / 'types' / 'float32.h'
    golden.write_text('/* changed */\n', encoding='utf-8')
    git(repo, 'add', '-A')
    git(repo, 'commit', '-q', '-m', 'test(ci): golden')
    result = _run(repo, '--base', 'HEAD~1')
    assert result.returncode == 1
    assert 'Goldens:' in result.stdout


def test_the_script_accepts_the_reason(tmp_path: Path):
    repo = _repo(tmp_path)
    golden = repo / 'gen' / 'tests' / 'golden' / 'types' / 'float32.h'
    golden.write_text('/* changed */\n', encoding='utf-8')
    git(repo, 'add', '-A')
    git(repo, 'commit', '-q', '-m', 'test(ci): golden')
    body = 'Goldens: regenerated for the new bound.\n'
    result = _run(repo, '--base', 'HEAD~1', '--env', 'PR_BODY_TEXT', body=body)
    assert result.returncode == 0, result.stdout + result.stderr


def test_an_unreadable_body_is_a_fix_not_a_silent_pass(tmp_path: Path):
    repo = _repo(tmp_path)
    result = _run(repo, '--base', 'HEAD~1', '--body-file', 'missing.md')
    assert result.returncode == 2

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The docs-surface check blocks user-visible changes without docs or a reason.

A pull request touching the surface in ci/docs-surface.txt must also touch
docs/ or README.md, or its body must carry a `docs: not needed` line with
the reason. Each case builds a throwaway tree with one defect and asserts
the checker names it; the last cases run the script itself, which fails
until the check exists.
"""

import subprocess
from pathlib import Path

import docs_surface_check
import pytest

ENTRIES = ['spec/protocol.md', 'core/include/', 'gen/r2s_gen/', 'examples/']


def test_a_change_outside_the_surface_passes():
    changed = ['scripts/push.sh', 'docs/firmware.md']
    assert docs_surface_check.evaluate(changed, '', ENTRIES) == []


def test_a_change_inside_docs_passes_without_a_marker():
    changed = ['core/include/r2s/r2s.h', 'docs/firmware.md']
    assert docs_surface_check.evaluate(changed, '', ENTRIES) == []


def test_a_readme_change_passes_without_a_marker():
    changed = ['gen/r2s_gen/cli.py', 'README.md']
    assert docs_surface_check.evaluate(changed, '', ENTRIES) == []


def test_a_surfaced_change_with_no_docs_and_no_marker_is_named():
    changed = ['core/include/r2s/r2s.h']
    found = docs_surface_check.evaluate(changed, '', ENTRIES)
    assert found == [
        'docs-surface: core/include/r2s/r2s.h touches user-visible surface '
        'with no docs/ or README.md change'
    ]


def test_a_marker_with_a_reason_passes():
    changed = ['spec/protocol.md']
    body = 'Closes #1\n\nTypo in a comment.\n\ndocs: not needed, comment-only fix.\n'
    assert docs_surface_check.evaluate(changed, body, ENTRIES) == []


def test_a_marker_without_a_reason_fails():
    changed = ['spec/protocol.md']
    found = docs_surface_check.evaluate(changed, 'Closes #1\n\ndocs: not needed\n', ENTRIES)
    assert len(found) == 1
    assert 'no reason' in found[0]


def test_a_marker_inside_a_fence_is_not_a_reason():
    changed = ['spec/protocol.md']
    body = 'Closes #1\n\n```\ndocs: not needed\n```\n'
    found = docs_surface_check.evaluate(changed, body, ENTRIES)
    assert any('no docs/' in problem for problem in found)


def test_an_examples_readme_alone_does_not_satisfy_the_check():
    changed = ['examples/arduino_minimal/arduino_minimal.ino', 'examples/README.md']
    found = docs_surface_check.evaluate(changed, '', ENTRIES)
    assert any('arduino_minimal.ino' in problem for problem in found)


def _repo(tmp_path: Path) -> Path:
    repo = tmp_path / 'repo'
    repo.mkdir()
    subprocess.run(['git', 'init', '-q', '-b', 'master', str(repo)], check=True)
    subprocess.run(['git', 'config', 'user.email', 't@example.com'], cwd=repo, check=True)
    subprocess.run(['git', 'config', 'user.name', 't'], cwd=repo, check=True)
    (repo / 'ci').mkdir()
    (repo / 'ci' / 'docs-surface.txt').write_text('core/include/\n', encoding='utf-8')
    (repo / 'core' / 'include').mkdir(parents=True)
    (repo / 'core' / 'include' / 'r2s.h').write_text('/* api */\n', encoding='utf-8')
    subprocess.run(['git', 'add', '-A'], cwd=repo, check=True)
    subprocess.run(['git', 'commit', '-q', '-m', 'test(ci): fixture'], cwd=repo, check=True)
    return repo


def _run(repo: Path, *args: str, body: str = '') -> subprocess.CompletedProcess:
    cmd = ['python3', str(Path(docs_surface_check.__file__)), *args]
    env = {'PATH': '/usr/bin:/bin', 'PR_BODY_TEXT': body}
    return subprocess.run(cmd, cwd=repo, capture_output=True, text=True, env=env)


def test_the_script_passes_a_documented_change(tmp_path):
    repo = _repo(tmp_path)
    (repo / 'docs').mkdir()
    (repo / 'docs' / 'x.md').write_text('# x\n', encoding='utf-8')
    subprocess.run(['git', 'add', '-A'], cwd=repo, check=True)
    subprocess.run(['git', 'commit', '-q', '-m', 'test(ci): docs'], cwd=repo, check=True)
    result = _run(repo, '--base', 'HEAD~1')
    assert result.returncode == 0, result.stdout + result.stderr


def test_the_script_fails_a_surfaced_change_without_docs(tmp_path):
    repo = _repo(tmp_path)
    (repo / 'core' / 'include' / 'r2s.h').write_text('/* changed */\n', encoding='utf-8')
    subprocess.run(['git', 'add', '-A'], cwd=repo, check=True)
    subprocess.run(['git', 'commit', '-q', '-m', 'test(ci): surfaced'], cwd=repo, check=True)
    result = _run(repo, '--base', 'HEAD~1')
    assert result.returncode == 1
    assert 'r2s.h' in result.stdout


def test_the_script_accepts_the_marker_with_a_reason(tmp_path):
    repo = _repo(tmp_path)
    (repo / 'core' / 'include' / 'r2s.h').write_text('/* changed */\n', encoding='utf-8')
    subprocess.run(['git', 'add', '-A'], cwd=repo, check=True)
    subprocess.run(['git', 'commit', '-q', '-m', 'test(ci): surfaced'], cwd=repo, check=True)
    body = 'docs: not needed, comment-only fix.\n'
    result = _run(repo, '--base', 'HEAD~1', '--env', 'PR_BODY_TEXT', body=body)
    assert result.returncode == 0, result.stdout + result.stderr


def test_the_surface_file_lists_each_ticket_category():
    text = Path('ci/docs-surface.txt').read_text(encoding='utf-8')
    assert 'spec/protocol.md' in text
    assert 'core/' in text
    assert 'gen/' in text
    assert 'bridge/' in text
    assert 'cpp/' in text
    assert 'examples/' in text
    assert 'versions.env' in text


@pytest.mark.parametrize('path', ['scripts/push.sh', '.github/workflows/ci.yml'])
def test_tooling_paths_are_not_surface(path):
    assert docs_surface_check.evaluate([path], '', ENTRIES) == []

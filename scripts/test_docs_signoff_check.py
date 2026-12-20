# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release gate refuses a tag without a matching docs sign-off.

The docs audit writes docs/release-signoff.md naming the audited release
commit. The check resolves it: a missing file refuses, a file naming
another commit refuses, and a file naming the release commit passes with
the commit and version for the tag step. Each case builds a throwaway
repository with one defect and asserts the verdict; the last cases run
the script itself, which fails until the gate exists.
"""

import os
import subprocess
from pathlib import Path

import docs_signoff_check
import pytest

VERSION = '1.2.3'


def git(repo: Path, *args: str) -> str:
    out = subprocess.run(['git', *args], cwd=repo, capture_output=True, text=True, check=True)
    return out.stdout.strip()


_marker_seq = 0


def commit(repo: Path, subject: str, version: str | None = None) -> None:
    global _marker_seq
    if version is not None:
        (repo / 'VERSION').write_text(version + '\n', encoding='utf-8')
    else:
        _marker_seq += 1
        (repo / 'marker').write_text(f'{subject}\n{_marker_seq}\n', encoding='utf-8')
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', subject)


def signoff(repo: Path, sha: str) -> None:
    (repo / 'docs').mkdir(exist_ok=True)
    (repo / 'docs' / 'release-signoff.md').write_text(
        f'{sha}\naudited: 2026-12-11\nticket: #981\nscope: every page\n', encoding='utf-8'
    )
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', 'docs: sign the release')


def release_repo(tmp_path: Path) -> Path:
    repo = tmp_path / 'repo'
    repo.mkdir()
    git(repo, 'init', '-q', '-b', 'master')
    git(repo, 'config', 'user.email', 't@example.com')
    git(repo, 'config', 'user.name', 't')
    commit(repo, 'feat(core): x', version='1.2.2')
    commit(repo, 'chore(release): v1.2.3 (#99)', version=VERSION)
    return repo


def test_a_sign_off_naming_head_passes_with_the_commit_and_version(tmp_path):
    repo = release_repo(tmp_path)
    head = git(repo, 'rev-parse', 'HEAD')
    signoff(repo, head)
    action, named, version = docs_signoff_check.resolve(str(repo))
    assert action == 'tag'
    assert named == head
    assert version == VERSION


def test_a_later_docs_touch_keeps_the_sign_off_valid(tmp_path):
    repo = release_repo(tmp_path)
    release = git(repo, 'rev-parse', 'HEAD')
    signoff(repo, release)
    commit(repo, 'docs: fix a typo')
    action, named, version = docs_signoff_check.resolve(str(repo))
    assert (action, named, version) == ('tag', release, VERSION)


def test_a_missing_sign_off_refuses(tmp_path):
    repo = release_repo(tmp_path)
    with pytest.raises(docs_signoff_check.Refusal, match='missing'):
        docs_signoff_check.resolve(str(repo))


def test_a_sign_off_naming_the_previous_release_refuses(tmp_path):
    repo = release_repo(tmp_path)
    old = git(repo, 'rev-parse', 'HEAD')
    signoff(repo, old)
    commit(repo, 'chore(release): v1.2.4 (#100)', version='1.2.4')
    with pytest.raises(docs_signoff_check.Refusal, match='re-audit'):
        docs_signoff_check.resolve(str(repo))


def test_a_sign_off_naming_no_commit_refuses(tmp_path):
    repo = release_repo(tmp_path)
    (repo / 'docs').mkdir(exist_ok=True)
    (repo / 'docs' / 'release-signoff.md').write_text('not a sha\n', encoding='utf-8')
    with pytest.raises(docs_signoff_check.Refusal, match='no full commit SHA'):
        docs_signoff_check.resolve(str(repo))


def test_an_unknown_sign_off_names_the_file_the_value_and_the_remedy(tmp_path):
    repo = release_repo(tmp_path)
    signoff(repo, '0' * 40)
    with pytest.raises(docs_signoff_check.Refusal) as excinfo:
        docs_signoff_check.resolve(str(repo))
    message = str(excinfo.value)
    assert 'docs/release-signoff.md' in message
    assert '0' * 40 in message
    assert 're-audit' in message


def test_a_stale_sign_off_names_the_file_the_value_and_the_remedy(tmp_path):
    repo = release_repo(tmp_path)
    old = git(repo, 'rev-parse', 'HEAD')
    signoff(repo, old)
    commit(repo, 'chore(release): v1.2.4 (#100)', version='1.2.4')
    with pytest.raises(docs_signoff_check.Refusal) as excinfo:
        docs_signoff_check.resolve(str(repo))
    message = str(excinfo.value)
    assert 'docs/release-signoff.md' in message
    assert old in message
    assert 're-audit' in message


def test_a_sign_off_naming_an_abbreviated_sha_refuses_as_no_full_sha(tmp_path):
    repo = release_repo(tmp_path)
    head = git(repo, 'rev-parse', 'HEAD')
    signoff(repo, head[:12])
    with pytest.raises(docs_signoff_check.Refusal, match='full commit SHA'):
        docs_signoff_check.resolve(str(repo))


def test_a_short_sign_off_names_the_file_the_value_and_the_remedy(tmp_path):
    repo = release_repo(tmp_path)
    (repo / 'docs').mkdir(exist_ok=True)
    (repo / 'docs' / 'release-signoff.md').write_text('not a sha\n', encoding='utf-8')
    with pytest.raises(docs_signoff_check.Refusal) as excinfo:
        docs_signoff_check.resolve(str(repo))
    message = str(excinfo.value)
    assert 'docs/release-signoff.md' in message
    assert 'not a sha' in message
    assert 're-audit' in message


def test_a_sign_off_naming_an_unknown_commit_refuses(tmp_path):
    repo = release_repo(tmp_path)
    signoff(repo, '0' * 40)
    with pytest.raises(docs_signoff_check.Refusal, match='no commit'):
        docs_signoff_check.resolve(str(repo))


def test_a_sign_off_naming_a_side_branch_refuses(tmp_path):
    repo = release_repo(tmp_path)
    release = git(repo, 'rev-parse', 'HEAD')
    git(repo, 'switch', '-q', '-c', 'side', 'HEAD~1')
    commit(repo, 'chore(release): v9.9.9', version='9.9.9')
    side = git(repo, 'rev-parse', 'HEAD')
    git(repo, 'switch', '-q', 'master')
    signoff(repo, side)
    assert side != release
    with pytest.raises(docs_signoff_check.Refusal, match='not on master'):
        docs_signoff_check.resolve(str(repo))


def test_a_side_branch_sign_off_names_the_file_the_value_and_the_remedy(tmp_path):
    repo = release_repo(tmp_path)
    git(repo, 'switch', '-q', '-c', 'side', 'HEAD~1')
    commit(repo, 'chore(release): v9.9.9', version='9.9.9')
    side = git(repo, 'rev-parse', 'HEAD')
    git(repo, 'switch', '-q', 'master')
    signoff(repo, side)
    with pytest.raises(docs_signoff_check.Refusal) as excinfo:
        docs_signoff_check.resolve(str(repo))
    message = str(excinfo.value)
    assert 'docs/release-signoff.md' in message
    assert side in message
    assert 're-audit' in message


def test_an_already_tagged_release_reports_a_skip(tmp_path):
    repo = release_repo(tmp_path)
    head = git(repo, 'rev-parse', 'HEAD')
    git(repo, 'tag', 'v' + VERSION)
    signoff(repo, head)
    action, named, version = docs_signoff_check.resolve(str(repo))
    assert (action, named, version) == ('skip', head, VERSION)


def _script() -> str:
    return str(Path(docs_signoff_check.__file__))


def _run(repo: Path, *args: str) -> subprocess.CompletedProcess:
    env = {'PATH': '/usr/bin:/bin'}
    if 'HOME' in os.environ:
        env['HOME'] = os.environ['HOME']
    return subprocess.run(
        ['python3', _script(), '--repo', str(repo), *args],
        capture_output=True,
        text=True,
        env=env,
    )


def test_the_script_passes_a_signed_release_and_reports_the_tag(tmp_path):
    repo = release_repo(tmp_path)
    head = git(repo, 'rev-parse', 'HEAD')
    signoff(repo, head)
    outputs = tmp_path / 'outputs'
    result = _run(repo, '--github-output', str(outputs))
    assert result.returncode == 0, result.stdout + result.stderr
    written = outputs.read_text(encoding='utf-8')
    assert f'commit={head}' in written
    assert f'version={VERSION}' in written
    assert 'action=tag' in written


def test_the_script_fails_a_missing_sign_off_with_a_clear_message(tmp_path):
    repo = release_repo(tmp_path)
    result = _run(repo)
    assert result.returncode == 1
    assert 'missing' in result.stdout

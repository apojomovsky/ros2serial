# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release preflight: one command saying go or no-go for a commit.

The preflight reads the six release gates for the commit at HEAD: the
nightly result on that commit, the rehearsal result on that commit, the
dry-run version, the isolated build from the rehearsal, the open pull
requests, and the docs sign-off. A stub gh answers the GitHub queries
from canned files, so each case builds a throwaway repository with one
defect and asserts the verdict and the failing line.
"""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent / 'release_preflight.py'
VERSION = '1.2.3'

GH_STUB = """\
#!/usr/bin/env bash
set -uo pipefail
[ -n "${R2S_STUB_DIR:-}" ] || { echo "stub gh: R2S_STUB_DIR is not set" >&2; exit 2; }
argv="$*"
if [[ "$argv" == *"pr list"* ]]; then cat "$R2S_STUB_DIR/prs.json"
elif [[ "$argv" == *"run view"* ]]; then cat "$R2S_STUB_DIR/jobs.json"
elif [[ "$argv" == *"nightly.yml"* ]]; then cat "$R2S_STUB_DIR/nightly.json"
elif [[ "$argv" == *"release.yml"* ]]; then cat "$R2S_STUB_DIR/dispatch.json"
else echo "stub gh: unexpected argv: $argv" >&2; exit 2; fi
"""


def git(repo: Path, *args: str) -> str:
    out = subprocess.run(['git', *args], cwd=repo, capture_output=True, text=True, check=True)
    return out.stdout.strip()


def repo_with_release(tmp_path: Path) -> Path:
    repo = tmp_path / 'repo'
    repo.mkdir()
    git(repo, 'init', '-q', '-b', 'master')
    git(repo, 'config', 'user.email', 't@example.com')
    git(repo, 'config', 'user.name', 't')
    (repo / 'VERSION').write_text(VERSION + '\n', encoding='utf-8')
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', 'feat(core): x')
    head = git(repo, 'rev-parse', 'HEAD')
    (repo / 'docs').mkdir(exist_ok=True)
    (repo / 'docs' / 'release-signoff.md').write_text(
        f'{head}\naudited: 2026-12-11\nticket: #981\nscope: every page\n', encoding='utf-8'
    )
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', 'docs: sign the release')
    return repo


def stub_gh(tmp_path: Path, nightly, dispatch, jobs, prs) -> Path:
    staged = tmp_path / 'stubs'
    staged.mkdir()
    (staged / 'nightly.json').write_text(json.dumps(nightly), encoding='utf-8')
    (staged / 'dispatch.json').write_text(json.dumps(dispatch), encoding='utf-8')
    (staged / 'jobs.json').write_text(json.dumps({'jobs': jobs}), encoding='utf-8')
    (staged / 'prs.json').write_text(json.dumps(prs), encoding='utf-8')
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    gh = bindir / 'gh'
    gh.write_text(GH_STUB, encoding='utf-8')
    gh.chmod(0o755)
    return bindir


def green_jobs() -> list:
    return [
        {
            'name': 'publish',
            'conclusion': 'success',
            'steps': [
                {'name': 'Confirm the publish guard on a rehearsal', 'conclusion': 'success'}
            ],
        },
        {'name': 'isolated / isolated (jazzy)', 'conclusion': 'success', 'steps': []},
        {'name': 'isolated / isolated (lyrical)', 'conclusion': 'success', 'steps': []},
    ]


def run_preflight(
    repo: Path, bindir: Path, staged: Path, *args: str
) -> subprocess.CompletedProcess:
    env = dict(os.environ)
    env['PATH'] = f'{bindir}{os.pathsep}{env["PATH"]}'
    env['R2S_STUB_DIR'] = str(staged)
    return subprocess.run(
        ['python3', str(SCRIPT), '--repo', str(repo), *args],
        capture_output=True,
        text=True,
        env=env,
    )


def go_fixture(sha: str):
    nightly = [
        {
            'databaseId': 1,
            'number': 94,
            'headSha': sha,
            'conclusion': 'success',
            'status': 'completed',
            'url': 'https://example.test/nightly/94',
            'event': 'schedule',
        }
    ]
    dispatch = [
        {
            'databaseId': 2,
            'number': 79,
            'headSha': sha,
            'conclusion': 'success',
            'status': 'completed',
            'url': 'https://example.test/rehearsal/79',
        }
    ]
    return nightly, dispatch, green_jobs(), []


def test_a_green_tree_reports_go_with_one_line_per_check(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    nightly, dispatch, jobs, prs = go_fixture(sha)
    bindir = stub_gh(tmp_path, nightly, dispatch, jobs, prs)
    result = run_preflight(repo, bindir, tmp_path / 'stubs')
    assert result.returncode == 0, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    assert lines[0] == f'go: {sha} is releasable'
    for check in ('nightly', 'rehearsal', 'dry-run', 'isolated', 'open-prs', 'sign-off'):
        assert any(line.startswith(f'{check}: go - ') for line in lines), result.stdout


def test_a_stale_nightly_reports_no_go_with_the_dispatch_command(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    old = git(repo, 'rev-parse', 'HEAD~1')
    nightly = [
        {
            'databaseId': 1,
            'number': 94,
            'headSha': old,
            'conclusion': 'success',
            'status': 'completed',
            'url': 'https://example.test/nightly/94',
            'event': 'schedule',
        }
    ]
    _, dispatch, jobs, prs = go_fixture(sha)
    bindir = stub_gh(tmp_path, nightly, dispatch, jobs, prs)
    result = run_preflight(repo, bindir, tmp_path / 'stubs')
    assert result.returncode == 1, result.stdout + result.stderr
    assert result.stdout.splitlines()[0].startswith('no-go: ')
    nightly_line = next(line for line in result.stdout.splitlines() if line.startswith('nightly:'))
    assert 'no-go' in nightly_line
    assert old[:12] in nightly_line
    assert 'gh workflow run nightly.yml' in nightly_line


def test_a_missing_rehearsal_reports_no_go_with_the_rehearsal_command(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    nightly, _, _, prs = go_fixture(sha)
    bindir = stub_gh(tmp_path, nightly, [], [], prs)
    result = run_preflight(repo, bindir, tmp_path / 'stubs')
    assert result.returncode == 1, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    rehearsal_line = next(line for line in lines if line.startswith('rehearsal:'))
    assert 'no-go' in rehearsal_line
    assert 'gh workflow run release.yml' in rehearsal_line
    isolated_line = next(line for line in lines if line.startswith('isolated:'))
    assert 'no-go' in isolated_line


def test_a_failed_rehearsal_names_the_run(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    nightly, _, _, prs = go_fixture(sha)
    dispatch = [
        {
            'databaseId': 2,
            'number': 77,
            'headSha': sha,
            'conclusion': 'failure',
            'status': 'completed',
            'url': 'https://example.test/rehearsal/77',
        }
    ]
    bindir = stub_gh(tmp_path, nightly, dispatch, [], prs)
    result = run_preflight(repo, bindir, tmp_path / 'stubs')
    assert result.returncode == 1, result.stdout + result.stderr
    rehearsal_line = next(
        line for line in result.stdout.splitlines() if line.startswith('rehearsal:')
    )
    assert 'no-go' in rehearsal_line
    assert 'https://example.test/rehearsal/77' in rehearsal_line


def test_a_running_rehearsal_reports_it_as_running(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    nightly, _, _, prs = go_fixture(sha)
    dispatch = [
        {
            'databaseId': 2,
            'number': 77,
            'headSha': sha,
            'conclusion': '',
            'status': 'in_progress',
            'url': 'https://example.test/rehearsal/77',
        }
    ]
    bindir = stub_gh(tmp_path, nightly, dispatch, [], prs)
    result = run_preflight(repo, bindir, tmp_path / 'stubs')
    assert result.returncode == 1, result.stdout + result.stderr
    rehearsal_line = next(
        line for line in result.stdout.splitlines() if line.startswith('rehearsal:')
    )
    assert 'no-go' in rehearsal_line
    assert 'still running' in rehearsal_line


def test_open_pull_requests_report_no_go_with_the_list_command(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    nightly, dispatch, jobs, _ = go_fixture(sha)
    prs = [{'number': 7, 'title': 'a fix', 'url': 'https://example.test/pull/7'}]
    bindir = stub_gh(tmp_path, nightly, dispatch, jobs, prs)
    result = run_preflight(repo, bindir, tmp_path / 'stubs')
    assert result.returncode == 1, result.stdout + result.stderr
    prs_line = next(line for line in result.stdout.splitlines() if line.startswith('open-prs:'))
    assert 'no-go' in prs_line
    assert '#7' in prs_line
    assert 'gh pr list --state open' in prs_line


def test_a_stale_sign_off_reports_no_go_with_the_audit_remedy(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    (repo / 'VERSION').write_text('1.2.4\n', encoding='utf-8')
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', 'chore(release): v1.2.4')
    new_sha = git(repo, 'rev-parse', 'HEAD')
    assert new_sha != sha
    nightly, dispatch, jobs, prs = go_fixture(new_sha)
    bindir = stub_gh(tmp_path, nightly, dispatch, jobs, prs)
    result = run_preflight(repo, bindir, tmp_path / 'stubs')
    assert result.returncode == 1, result.stdout + result.stderr
    signoff_line = next(
        line for line in result.stdout.splitlines() if line.startswith('sign-off:')
    )
    assert 'no-go' in signoff_line
    assert 're-audit' in signoff_line


def test_checks_selects_the_cut_gate_subset(tmp_path):
    repo = repo_with_release(tmp_path)
    sha = git(repo, 'rev-parse', 'HEAD')
    nightly = [
        {
            'databaseId': 1,
            'number': 94,
            'headSha': sha,
            'conclusion': 'success',
            'status': 'completed',
            'url': 'https://example.test/nightly/94',
            'event': 'schedule',
        }
    ]
    bindir = stub_gh(tmp_path, nightly, [], [], [])
    result = run_preflight(repo, bindir, tmp_path / 'stubs', '--checks', 'nightly,rehearsal')
    assert result.returncode == 1, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    assert lines[0].startswith('no-go: ')
    assert sorted(line.split(':')[0] for line in lines[1:]) == ['nightly', 'rehearsal']


def test_a_missing_gh_fails_as_an_environment_error(tmp_path):
    repo = repo_with_release(tmp_path)
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    for tool in ('git', 'bash'):
        target = shutil.which(tool)
        assert target, tool
        (bindir / tool).symlink_to(target)
    env = {'PATH': str(bindir), 'R2S_STUB_DIR': str(tmp_path)}
    result = subprocess.run(
        [sys.executable, str(SCRIPT), '--repo', str(repo)],
        capture_output=True,
        text=True,
        env=env,
    )
    assert result.returncode == 2
    assert 'gh' in result.stderr

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The publish guard: only the release commit on master publishes.

The publish job carries the only write scope, so its first step refuses a
tag that points off master or at a commit that is not the release commit for
the tag's version. The guard is inline shell, never a repository script, so
branch code beside the write token cannot reach it. This test runs the
guard's own shell from release.yml against fixture repositories: a tag off
master fails, a tag on a non-release commit fails, and only a tag on the
release commit passes.
"""

import os
import subprocess
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'release.yml'

GUARD_NAME = 'Refuse a tag off the release commit'


def publish_of(doc):
    (job,) = [job for name, job in doc['jobs'].items() if name == 'publish']
    return job


def guard_run():
    """The guard's own shell, read from release.yml so the two cannot drift."""
    doc = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))
    (step,) = [step for step in publish_of(doc)['steps'] if step.get('name') == GUARD_NAME]
    return str(step['run'])


def git(repo: Path, *args: str) -> str:
    out = subprocess.run(['git', *args], cwd=repo, capture_output=True, text=True, check=True)
    return out.stdout.strip()


_marker_seq = 0


def commit(repo: Path, subject: str, version: str | None = None) -> None:
    if version is not None:
        (repo / 'VERSION').write_text(version + '\n', encoding='utf-8')
    else:
        global _marker_seq
        _marker_seq += 1
        (repo / 'marker').write_text(f'{subject}\n{_marker_seq}\n', encoding='utf-8')
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', subject)


def release_base(repo: Path) -> None:
    """A master history ending in the release commit for 1.2.3."""
    git(repo, 'init', '-q', '-b', 'master')
    git(repo, 'config', 'user.email', 't@example.com')
    git(repo, 'config', 'user.name', 't')
    commit(repo, 'feat(core): x', version='1.2.2')
    commit(repo, 'chore(release): v1.2.3 (#99)', version='1.2.3')
    git(repo, 'update-ref', 'refs/remotes/origin/master', 'master')


def run_guard(repo: Path, tag: str) -> subprocess.CompletedProcess:
    env = dict(os.environ)
    env['GITHUB_REF_NAME'] = tag
    return subprocess.run(
        ['bash', '-c', guard_run()], cwd=repo, capture_output=True, text=True, env=env
    )


def fixture_on_release(tmp_path: Path) -> Path:
    repo = tmp_path / 'repo'
    repo.mkdir()
    release_base(repo)
    git(repo, 'tag', 'v1.2.3')
    return repo


def test_a_tag_on_the_release_commit_passes(tmp_path):
    assert run_guard(fixture_on_release(tmp_path), 'v1.2.3').returncode == 0


def test_a_tag_off_master_is_refused(tmp_path):
    """A release-shaped commit on a side branch never publishes: it is not on master."""
    repo = tmp_path / 'repo'
    repo.mkdir()
    release_base(repo)
    git(repo, 'switch', '-q', '-c', 'side', 'HEAD~1')
    commit(repo, 'chore(release): v9.9.9', version='9.9.9')
    git(repo, 'tag', 'v9.9.9')
    result = run_guard(repo, 'v9.9.9')
    assert result.returncode != 0
    assert 'master' in result.stdout + result.stderr


def test_a_tag_on_a_non_release_commit_is_refused(tmp_path):
    """A tag on a master commit with the wrong subject never publishes."""
    repo = tmp_path / 'repo'
    repo.mkdir()
    release_base(repo)
    git(repo, 'tag', 'v1.2.2', 'HEAD~1')
    result = run_guard(repo, 'v1.2.2')
    assert result.returncode != 0


def test_a_tag_past_the_release_commit_is_refused(tmp_path):
    """A tag on master past the release commit never publishes: VERSION last changed earlier."""
    repo = tmp_path / 'repo'
    repo.mkdir()
    release_base(repo)
    commit(repo, 'docs: touch the readme')
    git(repo, 'update-ref', 'refs/remotes/origin/master', 'master')
    git(repo, 'tag', 'v1.2.3')
    result = run_guard(repo, 'v1.2.3')
    assert result.returncode != 0
    assert 'VERSION' in result.stdout + result.stderr


def test_the_guard_runs_first_in_the_publish_job():
    """The guard fails before the download and the release creation."""
    doc = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))
    names = [step.get('name', '') for step in publish_of(doc)['steps']]
    assert names[1] == GUARD_NAME, names
    run = guard_run()
    assert 'GITHUB_REF_NAME' in run
    assert 'origin/master' in run
    assert 'VERSION' in run
    assert 'chore(release)' in run


def test_the_publish_job_still_runs_no_repository_script():
    """Beside the write token only inline shell and pinned actions run (#897)."""
    doc = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))
    job = publish_of(doc)
    runs = '\n'.join(str(step.get('run', '')) for step in job['steps'])
    bad = [marker for marker in ('scripts/', 'tools/', 'make ', 'task ') if marker in runs]
    assert not bad, 'the publish job runs a repository script: ' + ', '.join(bad)
    local = [
        str(step.get('uses', ''))
        for step in job['steps']
        if str(step.get('uses', '')).startswith(('./', '.github/'))
    ]
    assert not local, 'the publish job runs a local action: ' + ', '.join(local)


def test_the_publish_checkout_fetches_the_history_the_guard_reads():
    """Ancestry and the VERSION log need the full history, not a shallow tag."""
    doc = yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))
    (checkout,) = [
        step for step in publish_of(doc)['steps'] if 'checkout' in str(step.get('uses', ''))
    ]
    assert (checkout.get('with') or {}).get('fetch-depth') == 0

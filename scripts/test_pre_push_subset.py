# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The pre-push hook stays a five-minute host-only subset; CI owns the rest.

The hook keeps the force-push refusal, the prose gate and the
changed-files format gate, then checks only the pushed commit messages.
It never builds the dev image and never invokes a suite lane: every
heavy check (the Docker lanes, the end-to-end legs, coverage, budgets
and the rest) runs in CI. Each gated step has a hard timeout so a hung
step fails the push instead of holding a worker for an hour.
"""

import os
import subprocess
from pathlib import Path

from repo_fixtures import fixture
from repo_fixtures import git

ROOT = Path(__file__).resolve().parent.parent
HOOK = ROOT / '.githooks' / 'pre-push'

# Every lane the hook must never invoke. The prose, format and commit
# checks stay; the image build, the task runner and each suite section
# belong to CI and the takeoff ritual.
FORBIDDEN = (
    'R2S_LOCAL',
    'run-tasks',
    'ci-test.sh',
    'image test',
    'make ',
    'docker ',
    'pytest',
    'ctest',
    'colcon',
    'task ',
    'simavr',
    'qemu',
    'arduino',
    'platformio',
    'flock',
)


def hook_text() -> str:
    return HOOK.read_text()


def pre_push(wt: Path, stdin: str, **env) -> subprocess.CompletedProcess:
    merged = {**os.environ, **env}
    return subprocess.run(
        ['bash', str(HOOK), 'origin', 'url'],
        cwd=wt,
        input=stdin,
        capture_output=True,
        text=True,
        env=merged,
    )


def push_line(wt: Path) -> str:
    head = git(wt, 'rev-parse', 'HEAD').stdout.strip()
    return f'refs/heads/feat/1-thing {head} refs/heads/feat/1-thing {"0" * 40}\n'


def test_hook_keeps_the_fast_gates():
    text = hook_text()
    assert 'force push' in text
    assert 'prose_check.py' in text and '--verify' in text
    assert 'changed-format.sh' in text


def test_hook_invokes_no_suite_lane_or_image():
    text = hook_text()
    for lane in FORBIDDEN:
        assert lane not in text, f'pre-push hook invokes a heavy check: {lane!r}'


def test_hook_checks_the_pushed_commit_messages():
    assert 'commit_check.py' in hook_text()


def test_hook_has_a_hard_per_step_timeout():
    text = hook_text()
    assert 'R2S_PRE_PUSH_TIMEOUT' in text
    assert 'timeout' in text


def test_the_suite_override_is_ignored_outside_the_test_harness(tmp_path):
    """Outside the test harness the override is a bypass, so the hook runs the commit check."""
    _, wt = fixture(tmp_path)
    (wt / 'a.txt').write_text('a\n')
    git(wt, 'add', '-A')
    git(wt, 'commit', '-q', '-m', 'wip stuff')
    env = {k: v for k, v in os.environ.items() if k != 'PYTEST_CURRENT_TEST'}
    env.update({'R2S_PRE_PUSH_SUITE': 'true', 'R2S_PRE_PUSH_TIMEOUT': '60'})
    out = subprocess.run(
        ['bash', str(HOOK), 'origin', 'url'],
        cwd=wt,
        input=push_line(wt),
        capture_output=True,
        text=True,
        env=env,
    )
    assert out.returncode == 1, out.stdout + out.stderr
    assert 'commit check' in (out.stdout + out.stderr)
    assert 'ignoring R2S_PRE_PUSH_SUITE' in (out.stdout + out.stderr)


def test_the_suite_override_runs_under_the_test_harness(tmp_path):
    """Under pytest the override still replaces the commit check."""
    _, wt = fixture(tmp_path)
    (wt / 'a.txt').write_text('a\n')
    git(wt, 'add', '-A')
    git(wt, 'commit', '-q', '-m', 'wip stuff')
    out = pre_push(wt, push_line(wt), R2S_PRE_PUSH_SUITE='true', R2S_PRE_PUSH_TIMEOUT='60')
    assert out.returncode == 0, out.stdout + out.stderr


def test_a_slow_step_times_out_with_a_readable_message(tmp_path):
    """A hung step fails the push in seconds and names the slow step."""
    assert 'R2S_PRE_PUSH_TIMEOUT' in hook_text()
    _, wt = fixture(tmp_path)
    (wt / 'a.txt').write_text('a\n')
    git(wt, 'add', '-A')
    git(wt, 'commit', '-q', '-m', 'feat(core): a')
    out = pre_push(wt, push_line(wt), R2S_PRE_PUSH_SUITE='sleep 10', R2S_PRE_PUSH_TIMEOUT='1')
    assert out.returncode == 1, out.stdout + out.stderr
    assert 'timed out' in (out.stdout + out.stderr)
    assert 'R2S_PRE_PUSH_TIMEOUT' in (out.stdout + out.stderr)
    assert 'push checks (R2S_PRE_PUSH_SUITE)' in (out.stdout + out.stderr)


def test_a_bad_pushed_commit_message_fails_the_push(tmp_path):
    """The hook catches a non-conventional pushed commit without Docker."""
    assert 'commit_check.py' in hook_text()
    _, wt = fixture(tmp_path)
    (wt / 'a.txt').write_text('a\n')
    git(wt, 'add', '-A')
    git(wt, 'commit', '-q', '-m', 'wip stuff')
    out = pre_push(wt, push_line(wt), R2S_PRE_PUSH_TIMEOUT='60')
    assert out.returncode == 1, out.stdout + out.stderr
    assert 'commit check' in (out.stdout + out.stderr)
    assert 'subject must be' in (out.stdout + out.stderr)


def test_a_prose_violation_fails_the_push(tmp_path):
    """The hook blocks on a prose finding, not just names the gate."""
    _, wt = fixture(tmp_path)
    (wt / 'a.py').write_text('# a comment with an \u2014 em dash\n')
    git(wt, 'add', '-A')
    git(wt, 'commit', '-q', '-m', 'feat(core): a')
    out = pre_push(wt, push_line(wt), R2S_PRE_PUSH_TIMEOUT='60')
    assert out.returncode == 1, out.stdout + out.stderr
    assert 'prose gate' in (out.stdout + out.stderr)
    assert 'em-dash' in (out.stdout + out.stderr)


def test_a_format_finding_fails_the_push(tmp_path):
    """The hook blocks on a format finding, not just names the gate."""
    fake = tmp_path / 'bin'
    fake.mkdir()
    tool = fake / 'ament_cpplint'
    tool.write_text('#!/usr/bin/env bash\nprintf \'%s\\n\' "$1:1: fake finding"\n')
    tool.chmod(0o755)
    _, wt = fixture(tmp_path)
    (wt / 'a.cpp').write_text('int main() { return 0; }\n')
    git(wt, 'add', '-A')
    git(wt, 'commit', '-q', '-m', 'feat(core): a')
    path = str(fake) + os.pathsep + os.environ['PATH']
    out = pre_push(wt, push_line(wt), R2S_PRE_PUSH_TIMEOUT='60', PATH=path)
    assert out.returncode == 1, out.stdout + out.stderr
    assert 'format gate' in (out.stdout + out.stderr)
    assert 'fake finding' in (out.stdout + out.stderr)

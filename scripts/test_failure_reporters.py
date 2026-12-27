# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The scheduled runs report their failures, checked by running them.

The two reporter scripts and the watch steps of the weekly rehearsal run
here against a fake gh that rejects what the real one rejects. The report
job's step conditions are evaluated for red and green legs, because a step
condition does not see the jobs in needs unless it names them.
"""

import re
import subprocess
from pathlib import Path

import fake_gh
import pytest
from repo_fixtures import load_workflow

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / '.github' / 'workflows'
REHEARSAL = WORKFLOWS / 'release-rehearsal.yml'
NIGHTLY_SCRIPT = ROOT / 'scripts' / 'report-nightly-failure.sh'
REHEARSAL_SCRIPT = ROOT / 'scripts' / 'report-release-rehearsal.sh'
REHEARSAL_TITLE = 'Release rehearsal failed'
MUTATION = 'nightly / mutation (gen-1, 120)'
JOBS = [(7, MUTATION, 'cancelled'), (8, 'soak "x" $(id)', 'failure'), (9, 'fine', 'success')]
# More newer issues than one default page of gh issue list holds.
NEWER = [(number, f'Other {number}') for number in range(100, 140)]


def report(tmp_path, script, *args, **state):
    """Run one reporter on run 424242 and return what it asked gh to do."""
    env, log = fake_gh.install(tmp_path, **state)
    env.update(GH_REPO='owner/repo', GITHUB_SERVER_URL='https://github.com')
    proc = subprocess.run(
        ['bash', str(script), *args, '424242'], capture_output=True, text=True, env=env
    )
    assert proc.returncode == 0, proc.stderr
    return log.read_text()


def test_a_red_nightly_files_one_issue_per_failed_job(tmp_path):
    log = report(tmp_path, NIGHTLY_SCRIPT, jobs=JOBS)
    assert f'gh issue create --title Nightly {MUTATION} cancelled --label needs-triage' in log
    assert 'gh issue create --title Nightly soak "x" $(id) failed --label needs-triage' in log
    assert log.count('gh issue create') == 2
    assert 'actions/runs/424242/job/7' in log


def test_a_red_nightly_comments_on_the_issue_already_open(tmp_path):
    issues = [(12, f'Nightly {MUTATION} cancelled'), (13, 'Nightly soak "x" $(id) failed')]
    log = report(tmp_path, NIGHTLY_SCRIPT, jobs=JOBS, issues=issues + NEWER)
    assert 'gh issue comment 12 ' in log
    assert 'gh issue comment 13 ' in log
    assert 'gh issue create' not in log


def test_a_green_nightly_files_nothing(tmp_path):
    log = report(tmp_path, NIGHTLY_SCRIPT, jobs=[(9, 'fine', 'success')])
    assert 'gh issue' not in log


def test_a_red_rehearsal_files_the_issue(tmp_path):
    log = report(tmp_path, REHEARSAL_SCRIPT, jobs=JOBS, issues=NEWER)
    assert f'gh issue create --title {REHEARSAL_TITLE} --label bug' in log
    assert 'actions/runs/424242/job/7' in log


def test_a_red_rehearsal_comments_on_an_issue_past_the_first_page(tmp_path):
    log = report(tmp_path, REHEARSAL_SCRIPT, jobs=JOBS, issues=[(12, REHEARSAL_TITLE), *NEWER])
    assert 'gh issue comment 12 ' in log
    assert 'gh issue create' not in log


def test_a_green_rehearsal_closes_an_issue_past_the_first_page(tmp_path):
    log = report(tmp_path, REHEARSAL_SCRIPT, '--close', issues=[(12, REHEARSAL_TITLE), *NEWER])
    assert 'gh issue close 12 ' in log


def test_a_green_rehearsal_with_nothing_open_changes_nothing(tmp_path):
    log = report(tmp_path, REHEARSAL_SCRIPT, '--close', issues=NEWER)
    assert log.count('gh ') == log.count('gh issue list') == 1


@pytest.mark.parametrize('name', ['rehearsal', 'cut-dry-run'])
def test_the_watch_step_runs_outside_a_checkout(tmp_path, name):
    """The step runs in an empty directory with only the env it declares."""
    (step,) = [
        step
        for step in load_workflow(REHEARSAL)['jobs'][name]['steps']
        if 'gh run watch' in str(step.get('run', ''))
    ]
    env, log = fake_gh.install(tmp_path)
    env.update(step.get('env') or {})
    command = step['run'].replace('${{ steps.dispatch.outputs.run-id }}', '777')
    proc = subprocess.run(
        ['bash', '-e', '-c', command], cwd=tmp_path, capture_output=True, text=True, env=env
    )
    assert proc.returncode == 0, proc.stderr
    assert 'gh run watch 777 ' in log.read_text()


def test_every_gh_step_has_a_repository():
    """These gh subcommands need a checkout or GH_REPO to find the repository."""
    bare = []
    for path in sorted(WORKFLOWS.glob('*.yml')):
        doc = load_workflow(path)
        for name, job in doc['jobs'].items():
            checked_out = False
            for step in job.get('steps', []):
                checked_out = checked_out or 'actions/checkout@' in str(step.get('uses', ''))
                env = {}
                for scope in (doc, job, step):
                    env.update(scope.get('env') or {})
                needs_repo = re.search(
                    r'\bgh (run|issue|pr|workflow|release)\b', str(step.get('run', ''))
                )
                if needs_repo and not checked_out and 'GH_REPO' not in env:
                    bare.append(f'{path.name}: {name}: {step.get("name")}')
    assert not bare, 'gh steps with no repository: ' + ', '.join(bare)


def selected(condition, results):
    """Evaluate a step condition after a clean checkout, for these leg results."""
    expression = re.sub(r"contains\(needs\.\*\.result, ('\w+')\)", r'(\1 in results)', condition)
    expression = expression.replace('||', ' or ').replace('&&', ' and ').replace('!', ' not ')
    # The three status functions see only this job's earlier steps.
    names = {
        'results': results,
        'failure': lambda: False,
        'cancelled': lambda: False,
        'success': lambda: True,
    }
    return bool(eval(expression, {'__builtins__': {}}, names))


@pytest.mark.parametrize(
    ('results', 'closes'),
    [
        (('success', 'success', 'success'), True),
        (('failure', 'success', 'success'), False),
        (('success', 'success', 'cancelled'), False),
    ],
)
def test_the_report_job_files_on_red_and_closes_on_green(results, closes):
    steps = [
        step
        for step in load_workflow(REHEARSAL)['jobs']['report']['steps']
        if REHEARSAL_SCRIPT.name in str(step.get('run', ''))
    ]
    ran = ['--close' in step['run'] for step in steps if selected(str(step['if']), results)]
    assert ran == [closes]

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Least-privilege workflow scopes and context passed through env."""

import re
from pathlib import Path

from repo_fixtures import load_workflow

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / '.github' / 'workflows'
ACTIONS = ROOT / '.github' / 'actions'
REPO_RUN = ('scripts/', 'tools/', 'r2s_gen', 'task ')

FORBIDDEN = re.compile(r'\$\{\{\s*(github|secrets|inputs)(\s*\.|\s*\}\})')


def run_steps_of(doc):
    """Every step with a run: body, in workflow jobs and composite actions."""
    steps = []
    for job_name, job in (doc.get('jobs') or {}).items():
        for step in job.get('steps', []) or []:
            if step.get('run'):
                steps.append((job_name, step))
    for step in (doc.get('runs') or {}).get('steps', []) or []:
        if step.get('run'):
            steps.append((str(step.get('name', 'action')), step))
    return steps


def runs_make(text):
    return re.search(r'(^|[\s;&|])make($|[\s;&|])', text) is not None


def document(name):
    return load_workflow(WORKFLOWS / name)


def test_pages_grants_write_scopes_on_deploy_only():
    doc = document('pages.yml')
    assert (doc.get('permissions') or {}).get('contents') == 'read'
    for scope in ('pages', 'id-token'):
        assert (doc.get('permissions') or {}).get(scope) != 'write', (
            f'top level grants {scope}: write'
        )
    jobs = doc.get('jobs') or {}
    build = jobs.get('build') or {}
    deploy = jobs.get('deploy') or {}
    for scope in ('pages', 'id-token'):
        assert (build.get('permissions') or {}).get(scope) != 'write', (
            f'build grants {scope}: write'
        )
    assert deploy.get('permissions', {}).get('pages') == 'write'
    assert deploy.get('permissions', {}).get('id-token') == 'write'
    writers = sorted(
        name
        for name, job in jobs.items()
        if (job.get('permissions') or {}).get('pages') == 'write'
    )
    assert writers == ['deploy'], writers


def runs_repository_code(job):
    for step in job.get('steps', []) or []:
        run = str(step.get('run', ''))
        if any(marker in run for marker in REPO_RUN) or runs_make(run):
            return True
        if str(step.get('uses', '')).startswith('./.github/'):
            return True
    return False


def id_token_holders():
    found = []
    for path in sorted(WORKFLOWS.glob('*.yml')):
        doc = load_workflow(path)
        if (doc.get('permissions') or {}).get('id-token') == 'write':
            for job_name, job in (doc.get('jobs') or {}).items():
                if 'permissions' not in job:
                    found.append((path.name, job_name, job))
        for job_name, job in (doc.get('jobs') or {}).items():
            if (job.get('permissions') or {}).get('id-token') == 'write':
                found.append((path.name, job_name, job))
    return found


def test_id_token_write_runs_no_repository_code():
    holders = id_token_holders()
    assert holders, 'no job holds id-token: write'
    bad = [f'{name}.{job}' for name, job, body in holders if runs_repository_code(body)]
    assert not bad, 'id-token: write runs repository code: ' + '; '.join(bad)


def test_budgets_runs_with_contents_read_only():
    doc = document('ci.yml')
    job = (doc.get('jobs') or {}).get('budgets') or {}
    permissions = job.get('permissions') or {}
    assert permissions == {'contents': 'read'}, permissions


def test_no_run_block_interpolates_context_directly():
    bad = []
    docs = [(path.name, load_workflow(path)) for path in sorted(WORKFLOWS.glob('*.yml'))]
    docs += [
        (f'actions/{path.name}', load_workflow(path)) for path in sorted(ACTIONS.rglob('*.yml'))
    ]
    for name, doc in docs:
        for job_name, step in run_steps_of(doc):
            if FORBIDDEN.search(str(step.get('run', ''))):
                bad.append(f'{name}.{job_name}: {str(step["run"]).strip()[:80]}')
    assert not bad, 'run: interpolates context directly: ' + '; '.join(bad)

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Least-privilege workflow scopes and context passed through env."""

import re
from pathlib import Path

import yaml
from repo_fixtures import load_workflow

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / '.github' / 'workflows'
REPO_RUN = ('scripts/', 'tools/', 'make ', 'task ')

FORBIDDEN = re.compile(r'\$\{\{\s*(github\.|secrets\.|inputs\.)')


def document(name):
    return load_workflow(WORKFLOWS / name)


def test_pages_grants_write_scopes_on_deploy_only():
    doc = document('pages.yml')
    assert (doc.get('permissions') or {}).get('contents') == 'read'
    jobs = doc.get('jobs') or {}
    build = jobs.get('build') or {}
    deploy = jobs.get('deploy') or {}
    for scope in ('pages', 'id-token'):
        assert (build.get('permissions') or {}).get(scope) != 'write', (
            f'build grants {scope}: write'
        )
    assert deploy.get('permissions', {}).get('pages') == 'write'
    assert deploy.get('permissions', {}).get('id-token') == 'write'


def runs_repository_code(job):
    for step in job.get('steps', []) or []:
        run = str(step.get('run', ''))
        if any(marker in run for marker in REPO_RUN):
            return True
        if str(step.get('uses', '')).startswith('./.github/'):
            return True
    return False


def id_token_holders():
    found = []
    for path in sorted(WORKFLOWS.glob('*.yml')):
        doc = load_workflow(path)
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
    assert permissions.get('contents') == 'read', permissions
    assert permissions.get('pull-requests', 'read') != 'write', permissions


def test_no_run_block_interpolates_context_directly():
    bad = []
    for path in sorted(WORKFLOWS.glob('*.yml')):
        doc = load_workflow(path)
        for job_name, job in (doc.get('jobs') or {}).items():
            for step in job.get('steps', []) or []:
                run = step.get('run', '')
                if run and FORBIDDEN.search(str(run)):
                    bad.append(f'{path.name}.{job_name}: {str(run).strip()[:80]}')
    assert not bad, 'run: interpolates context directly: ' + '; '.join(bad)

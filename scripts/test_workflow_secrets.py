# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Secrets and sudo stay in trusted workflow contexts.

A pull request runs code from the branch under test, so a job the pull
request can reach carries no secret beyond the default token and runs no
repository script through sudo. A check that needs more runs from
master-owned code: a push to master, the schedule, or a checkout of the
base commit for that step alone, the way pr-body already checks the body
from the base.
"""

import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / '.github' / 'workflows'

INPUT_GATE = re.compile(r'\$\{\{\s*inputs\.([A-Za-z_][A-Za-z0-9_]*)\s*\}\}')
SECRET = re.compile(r'secrets\.([A-Za-z_][A-Za-z0-9_]*)')
REPO_RUN = ('scripts/', 'tools/', 'make ', 'task ')


def document(path):
    """Parse one workflow file."""
    assert path.is_file(), f'{path.name} is missing'
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def triggers(doc):
    """The workflow triggers as a mapping, whatever shape on takes."""
    found = doc.get(True, doc.get('on')) or {}
    if isinstance(found, list):
        return {item: {} for item in found}
    return found if isinstance(found, dict) else {}


def called_workflow(job):
    """The local reusable workflow a job calls, or empty."""
    uses = str(job.get('uses', ''))
    prefix = './.github/workflows/'
    if uses.startswith(prefix):
        return uses[len(prefix) :].split('#')[0].strip()
    return ''


def pr_reachable_files(docs):
    """Workflow files a pull request can run, following local calls.

    A call guarded to tags stays out: release.yml calls the nightly jobs
    on a version tag only, so that edge never carries pull request code.
    """
    reachable = {name for name, doc in docs.items() if 'pull_request' in triggers(doc)}
    changed = True
    while changed:
        changed = False
        for name, doc in docs.items():
            if name not in reachable:
                continue
            for job in (doc.get('jobs') or {}).values():
                target = called_workflow(job)
                if target and 'refs/tags/' not in str(job.get('if', '')):
                    if target not in reachable:
                        reachable.add(target)
                        changed = True
    return reachable


def pr_callers(docs, files, target):
    """Active pull request edges calling one reusable workflow."""
    return [
        job
        for name, doc in docs.items()
        if name in files
        for job in (doc.get('jobs') or {}).values()
        if called_workflow(job) == target and 'refs/tags/' not in str(job.get('if', ''))
    ]


def input_default(doc, name):
    """The default of one workflow_call input, false when undeclared."""
    inputs = (triggers(doc).get('workflow_call') or {}).get('inputs') or {}
    return (inputs.get(name) or {}).get('default', False)


def job_runs_on_pull_request(doc, job, callers):
    """Whether a called job can run under a pull request caller.

    An input gate holds unless a caller passes or defaults that input to
    true; an expression may hold on a pull request, so it counts as true.
    Any other gate stays reachable, and only a tag guard confines a job
    to trusted code.
    """
    condition = str(job.get('if', '')).strip()
    if 'refs/tags/' in condition:
        return False
    gate = INPUT_GATE.fullmatch(condition)
    if not gate:
        return True
    name = gate.group(1)
    for caller in callers:
        passed = (caller.get('with') or {}).get(name, None)
        if passed is None:
            value = input_default(doc, name)
        elif isinstance(passed, bool):
            value = passed
        else:
            value = True
        if value:
            return True
    return False


def runs_from_base_only(job):
    """Whether every checkout in a job pins the base commit.

    The base is master-owned code, so such a job never runs the branch
    under test even when a pull request triggers its workflow.
    """
    checkouts = [step for step in job.get('steps', []) if 'checkout' in str(step.get('uses', ''))]
    return bool(checkouts) and all(
        'base.sha' in str((step.get('with') or {}).get('ref', '')) for step in checkouts
    )


def pr_reachable_jobs():
    """Every (file, job, body) that can run pull request code."""
    docs = {path.name: document(path) for path in sorted(WORKFLOWS.glob('*.yml'))}
    files = pr_reachable_files(docs)
    found = []
    for name in sorted(files):
        doc = docs[name]
        if 'pull_request' in triggers(doc):
            # A job confined to tags never runs on a pull request, the same
            # edge the call analysis below already skips for reusable calls.
            found.extend(
                (name, job_name, job)
                for job_name, job in (doc.get('jobs') or {}).items()
                if 'refs/tags/' not in str(job.get('if', '')) and not runs_from_base_only(job)
            )
        else:
            callers = pr_callers(docs, files, name)
            found.extend(
                (name, job_name, job)
                for job_name, job in (doc.get('jobs') or {}).items()
                if job_runs_on_pull_request(doc, job, callers)
            )
    return found


def non_default_secrets(job):
    """Secret names a job references beyond the default token."""
    return sorted({hit for hit in SECRET.findall(str(job)) if hit != 'GITHUB_TOKEN'})


def sudo_repo_runs(job):
    """First lines of steps that put sudo in front of a repository script."""
    runs = []
    for step in job.get('steps', []):
        run = str(step.get('run', ''))
        if 'sudo' in run and any(marker in run for marker in REPO_RUN):
            runs.append(run.strip().splitlines()[0])
    return runs


def test_reachability_covers_the_known_pull_request_surface():
    """The analysis must see the callers, or the rules below pass empty."""
    names = {name for name, _, _ in pr_reachable_jobs()}
    assert {'ci.yml', 'pr-title.yml', 'nightly-jobs.yml'} <= names, sorted(names)


def test_no_pull_request_job_references_a_non_default_secret():
    bad = [
        f'{name}.{job_name} references secrets.{secret}'
        for name, job_name, job in pr_reachable_jobs()
        for secret in non_default_secrets(job)
    ]
    assert not bad, 'a pull request reaches past the default token: ' + '; '.join(bad)


def test_no_pull_request_job_runs_a_repo_script_through_sudo():
    bad = [
        f'{name}.{job_name} runs {line}'
        for name, job_name, job in pr_reachable_jobs()
        for line in sudo_repo_runs(job)
    ]
    assert not bad, 'a pull request runs a repo script elevated: ' + '; '.join(bad)


def test_no_pull_request_call_passes_secrets_to_a_reusable_workflow():
    """An inherit would hand every secret to branch code, so pass none."""
    docs = {path.name: document(path) for path in sorted(WORKFLOWS.glob('*.yml'))}
    files = pr_reachable_files(docs)
    bad = [
        f'{name}.{job_name} passes secrets: {job["secrets"]}'
        for name, doc in docs.items()
        if name in files
        for job_name, job in (doc.get('jobs') or {}).items()
        if called_workflow(job)
        and 'refs/tags/' not in str(job.get('if', ''))
        and job.get('secrets')
    ]
    assert not bad, 'a pull request call hands secrets over: ' + '; '.join(bad)


def test_a_secret_bearing_job_checks_out_the_base_commit():
    """The elevated check survives, but from master-owned code alone."""
    docs = {path.name: document(path) for path in sorted(WORKFLOWS.glob('*.yml'))}
    files = pr_reachable_files(docs)
    holders = [
        (name, job_name, job)
        for name in sorted(files)
        for job_name, job in (docs[name].get('jobs') or {}).items()
        if non_default_secrets(job)
    ]
    assert holders, 'the trusted-context check went missing instead of moving'
    for name, job_name, job in holders:
        # A job confined to tags never runs branch code, so a secret there
        # is as confined as one checked out from the base commit.
        if 'refs/tags/' in str(job.get('if', '')):
            continue
        if runs_from_base_only(job):
            continue
        if 'pull_request' in triggers(docs[name]):
            raise AssertionError(f'{name}.{job_name} runs a secret on branch code')
        callers = pr_callers(docs, files, name)
        assert not job_runs_on_pull_request(docs[name], job, callers), (
            f'{name}.{job_name} runs a secret on branch code'
        )

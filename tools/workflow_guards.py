# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Fail a workflow whose job can be skipped through its own needs chain.

A job whose `if:` names no status function inherits the implicit success
check over its whole needs chain: one skipped need skips the job with no
failure and no signal. The release publish once had that shape while the
build it needed tolerated the nightly caller concluding skipped. This
script fails on that shape in every workflow file: a checked job fails
when any job in its transitive needs can be skipped through an `if:`, a
reusable call whose called jobs can be skipped, or a matrix that can be
empty.

Usage: python3 tools/workflow_guards.py [--workflows DIR].
"""

import argparse
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_WORKFLOWS = ROOT / '.github' / 'workflows'

STATUS_FUNCTIONS = ('always()', 'success()', 'failure()', 'cancelled()')


def has_status_function(condition) -> bool:
    """A status function lifts the implicit success check over the needs."""
    return any(function in str(condition) for function in STATUS_FUNCTIONS)


def _needs_of(job) -> list:
    needs = job.get('needs', [])
    if isinstance(needs, str):
        return [needs]
    return list(needs or [])


def _called_path(uses, workflows_dir: Path) -> Path | None:
    """A local reusable call resolved against the repository root."""
    text = str(uses or '')
    if not text.startswith('./'):
        return None
    return workflows_dir.parent.parent / text[2:]


def _matrix_can_be_empty(job) -> bool:
    matrix = (job.get('strategy') or {}).get('matrix')
    return matrix is not None and ('fromJSON' in str(matrix) or 'needs.' in str(matrix))


def _job_can_be_skipped(name, jobs, workflows_dir: Path, stack) -> str | None:
    """The reasons one job can conclude skipped, or None when it cannot."""
    if name in stack:
        return None
    job = jobs.get(name)
    if not isinstance(job, dict):
        return None
    causes = []
    if job.get('if') is not None:
        causes.append('it has an if that can be false')
    if _matrix_can_be_empty(job):
        causes.append('its matrix can be empty')
    if job.get('uses') is not None:
        called = _called_path(job.get('uses'), workflows_dir)
        if called is None or not called.is_file():
            causes.append('it calls a workflow this check cannot read')
        else:
            try:
                called_jobs = yaml.safe_load(called.read_text(encoding='utf-8')).get('jobs') or {}
            except yaml.YAMLError:
                called_jobs = None
            if called_jobs is None:
                causes.append('it calls a workflow this check cannot read')
            elif called_jobs and all(
                _job_can_be_skipped(called_name, called_jobs, called.parent, stack + (name,))
                is not None
                for called_name in called_jobs
            ):
                causes.append('its called workflow ' + called.name + ' can conclude skipped')
    for need in _needs_of(job):
        reason = _job_can_be_skipped(need, jobs, workflows_dir, stack + (name,))
        if reason is not None:
            causes.append("it needs '" + need + "' which can be skipped: " + reason)
    return '; '.join(causes) or None


def check_workflow(path: Path, workflows_dir: Path) -> list:
    """The skipped-gate errors in one workflow file."""
    try:
        doc = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    except yaml.YAMLError as err:
        return [path.name + ': the workflow does not parse: ' + str(err)]
    jobs = doc.get('jobs') or {}
    errors = []
    for name, job in jobs.items():
        if not isinstance(job, dict):
            continue
        if has_status_function(job.get('if')):
            continue
        for need in _needs_of(job):
            reason = _job_can_be_skipped(need, jobs, workflows_dir, (name,))
            if reason is not None:
                errors.append(
                    path.name
                    + ": job '"
                    + name
                    + "' needs '"
                    + need
                    + "' which can be skipped ("
                    + reason
                    + ')'
                )
                break
    return errors


def check_all(workflows_dir: Path = DEFAULT_WORKFLOWS) -> list:
    """The skipped-gate errors in every workflow file of one directory."""
    errors = []
    for path in sorted([*workflows_dir.glob('*.yml'), *workflows_dir.glob('*.yaml')]):
        errors.extend(check_workflow(path, workflows_dir))
    return errors


def main(argv=None) -> int:
    """Run the guard over every workflow file and report each skipped gate."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workflows', type=Path, default=DEFAULT_WORKFLOWS)
    args = parser.parse_args(argv)
    errors = check_all(args.workflows)
    for error in errors:
        print(error)
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())

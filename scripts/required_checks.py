# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Required checks match the gates the workflows run.

The master protection ruleset names every check that must pass before
a merge. This module derives the same names from the workflow files,
so a gate added in one place and missed in the other fails the drift
gate instead of silently under-protecting master or blocking a merge.
The farm matrix stays advisory by decision on #900, the nightly caller
is never a required gate, and the path-gated release job is not an
always-on gate, so all three stay out. The isolated caller is the
exception: it always runs so its inner checks always report, and the
ruleset requires them.
"""

import argparse
import json
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / '.github' / 'workflows'
VERSIONS = ROOT / 'ci' / 'versions.env'

# Gates outside ci.yml that the ruleset requires, by file and job name.
EXTRA_JOBS = {
    'pr-title.yml': ('commits', 'merge-settings'),
    'pr-body.yml': ('newlines', 'docs-surface'),
    'farm.yml': ('pins',),
}

PIN = re.compile(r'^ROS_([A-Z0-9]+)_IMAGE=(.*)$')


def document(path):
    """Parse one workflow file."""
    assert Path(path).is_file(), f'{Path(path).name} is missing'
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def distros(versions_path=VERSIONS):
    """Distro names from the ROS image pins, in file order."""
    found = []
    for line in Path(versions_path).read_text(encoding='utf-8').splitlines():
        hit = PIN.match(line.strip())
        if hit:
            found.append(hit.group(1).lower())
    assert found, f'{Path(versions_path).name} pins no ROS distro image'
    return found


def matrix_jobs(doc):
    """Names of ci.yml jobs carrying a strategy matrix."""
    return {
        name
        for name, job in (doc.get('jobs') or {}).items()
        if 'matrix' in (job.get('strategy') or {})
    }


def expand(job_name, job, distro_list):
    """Check names one ci.yml job reports, matrix expanded."""
    if job_name == 'scripts':
        return {f'scripts ({shard})' for shard in job['strategy']['matrix']['shard']}
    if job_name == 'bridge':
        return {f'bridge ({distro})' for distro in distro_list}
    if job_name == 'e2e-posix':
        rmws = job['strategy']['matrix']['rmw']
        return {f'e2e-posix ({distro}, {rmw})' for distro in distro_list for rmw in rmws}
    if job_name == 'e2e-avr':
        return {f'e2e-avr ({shard})' for shard in job['strategy']['matrix']['shard']}
    raise ValueError(f'ci.yml job {job_name} has a matrix with no expansion')


def ci_checks(doc, distro_list):
    """Check names from ci.yml, minus advisory jobs and reusable callers.

    A job with continue-on-error stays advisory, and a reusable workflow
    call never reports its own name on a pull request, only its inner
    jobs do, so neither can be a required check. The isolated caller is
    expanded separately by isolated_checks.
    """
    expanded = {'scripts', 'bridge', 'e2e-posix', 'e2e-avr'}
    unknown = matrix_jobs(doc) - expanded
    assert not unknown, f'ci.yml matrix jobs with no expansion: {sorted(unknown)}'
    names = set()
    for job_name, job in (doc.get('jobs') or {}).items():
        if job.get('continue-on-error'):
            continue
        if job.get('uses'):
            continue
        if job_name in expanded:
            names |= expand(job_name, job, distro_list)
        else:
            names.add(job_name)
    return names


# The ci.yml job calling the reusable isolated package build. The call
# always runs so its inner checks always report, and the ruleset requires
# them: the pins setup job and one leg per distro the caller selects.
ISOLATED_CALLER = 'isolated'
ISOLATED_WORKFLOW = 'isolated-package-build.yml'


def isolated_checks(ci_doc, root=ROOT):
    """Check names the isolated package build reports on a pull request.

    A skipped reusable call reports only the bare caller name, never its
    inner jobs, so the ci.yml caller always runs and the steps inside gate
    on its selection (#702). The pins job always runs and reports
    `isolated / pins`; the matrix job always expands over the caller's
    distros and reports one `isolated / isolated (distro)` leg per distro,
    skipped when the pull request did not select it.
    """
    root = Path(root)
    job = (ci_doc.get('jobs') or {}).get(ISOLATED_CALLER) or {}
    if ISOLATED_WORKFLOW not in str(job.get('uses') or ''):
        return set()
    called = document(root / '.github' / 'workflows' / ISOLATED_WORKFLOW)
    only = (job.get('with') or {}).get('only_distro') or ''
    names = set()
    for inner_name, inner in (called.get('jobs') or {}).items():
        if 'matrix' in (inner.get('strategy') or {}):
            selected = [only] if only else distros(root / 'ci' / 'versions.env')
            names |= {f'{ISOLATED_CALLER} / {inner_name} ({distro})' for distro in selected}
        else:
            names.add(f'{ISOLATED_CALLER} / {inner_name}')
    return names


def extra_checks(workflows_dir=WORKFLOWS):
    """The required gates that live outside ci.yml."""
    names = set()
    for filename, wanted in EXTRA_JOBS.items():
        doc = document(Path(workflows_dir) / filename)
        have = set((doc.get('jobs') or {}).keys())
        missing = set(wanted) - have
        assert not missing, f'{filename} lost its required jobs: {sorted(missing)}'
        names |= set(wanted)
    return names


def expected_checks(root=ROOT):
    """Every check name the ruleset must require."""
    root = Path(root)
    doc = document(root / '.github' / 'workflows' / 'ci.yml')
    return (
        ci_checks(doc, distros(root / 'ci' / 'versions.env'))
        | extra_checks(root / '.github' / 'workflows')
        | isolated_checks(doc, root)
    )


def settings_contexts(path):
    """Check names a ruleset payload file requires."""
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    found = set()
    for rule in data.get('rules', []):
        if rule.get('type') != 'required_status_checks':
            continue
        entries = (rule.get('parameters') or {}).get('required_status_checks', [])
        found |= {entry['context'] for entry in entries}
    return found


def drift(expected, actual):
    """Problem lines for a missing or an extra required check."""
    problems = [f'missing required check: {name}' for name in sorted(set(expected) - set(actual))]
    problems += [f'extra required check: {name}' for name in sorted(set(actual) - set(expected))]
    return problems


def main(argv=None):
    """Compare the live ruleset against the workflow gates."""
    parser = argparse.ArgumentParser(description='fail on required-check drift')
    parser.add_argument('--root', default=str(ROOT))
    parser.add_argument('--settings', required=True)
    args = parser.parse_args(argv)
    try:
        actual = settings_contexts(args.settings)
    except (OSError, ValueError) as exc:
        print(f'required-checks: the settings cannot be read: {exc}', file=sys.stderr)
        return 75
    try:
        expected = expected_checks(args.root)
    except (OSError, AssertionError, ValueError) as exc:
        print(f'required-checks: the workflow gates cannot be derived: {exc}', file=sys.stderr)
        return 1
    problems = drift(expected, actual)
    for line in problems:
        print(f'required-checks: {line}', file=sys.stderr)
    if problems:
        return 1
    print(f'required-checks: {len(expected)} required checks match the workflow gates')
    return 0


if __name__ == '__main__':
    sys.exit(main())

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release cut refuses a commit nobody rehearsed.

A real cut (dry_run=false) fails when the nightly or the rehearsal is
not green on the commit it would cut, with the preflight's one-line
reason, unless the explicit force input is set and the run summary
records it. This test pins that contract on the workflow file: the
force input, the gate step on the real-cut path, and the summary entry
on the forced path.
"""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'cut-release.yml'


def workflow():
    assert WORKFLOW.is_file(), 'cut-release.yml is missing'
    return yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))


def prepare_of(doc):
    (job,) = [job for name, job in doc['jobs'].items() if name == 'prepare']
    return job


def inputs_of(doc):
    on = doc.get(True, doc.get('on'))
    return on['workflow_dispatch']['inputs']


def test_the_cut_has_an_explicit_force_input():
    force = inputs_of(workflow())['force']
    assert force['type'] == 'boolean'
    assert force['default'] is False


def gate_steps(doc):
    return [
        step
        for step in prepare_of(doc)['steps']
        if 'release_preflight.py' in str(step.get('run', ''))
    ]


def test_the_real_cut_refuses_an_unrehearsed_commit():
    (gate,) = [
        step
        for step in gate_steps(workflow())
        if 'GITHUB_STEP_SUMMARY' not in str(step.get('run', ''))
    ]
    run = str(gate['run'])
    assert '--checks nightly,rehearsal' in run
    assert '|| true' not in run
    assert 'continue-on-error' not in str(gate)
    condition = str(gate.get('if', ''))
    assert 'dry_run' in condition
    assert 'force' in condition


def test_the_forced_cut_records_the_bypass_in_the_run_summary():
    summaries = [
        step
        for step in gate_steps(workflow())
        if 'GITHUB_STEP_SUMMARY' in str(step.get('run', ''))
    ]
    assert summaries, 'no forced-cut step writes the run summary'
    for step in summaries:
        assert 'force' in str(step.get('if', ''))
        assert '|| true' in str(step.get('run', ''))


def test_the_cut_serializes_with_itself_only():
    """The cut waits behind no tag publish and no pull request dry run:
    it keeps its own static lane while the release lanes per ref."""
    concurrency = workflow().get('concurrency', '')
    if isinstance(concurrency, dict):
        group = str(concurrency.get('group', ''))
    else:
        group = str(concurrency)
    assert group == 'cut-release', 'the cut shares a lane with the release: ' + group


def test_the_dry_run_still_prints_the_version_without_a_gate():
    doc = workflow()
    assert inputs_of(doc)['dry_run']['default'] is True
    dry = [
        step
        for step in prepare_of(doc)['steps']
        if 'dry-run' in str(step.get('run', '')).lower()
        or 'dry run' in str(step.get('name', '')).lower()
    ]
    assert dry, 'the dry-run path is missing'

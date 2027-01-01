# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release cut refuses a commit nobody rehearsed.

A real cut (dry_run=false) fails when the nightly or the rehearsal is
not green on the commit it would cut, with the preflight's one-line
reason, unless the explicit force input is set and the run summary
records it. This test pins that contract on the workflow file: the
force input, the gate step on the real-cut path, and the summary entry
on the forced path. It also runs the release step against stubs, because
neither the dry run nor the rehearsal reaches that step: the tree must be
clean while release.sh runs, or its regeneration check refuses the cut.
"""

import os
import re
from pathlib import Path

from repo_fixtures import fixture
from repo_fixtures import git
from repo_fixtures import load_workflow
from repo_fixtures import run

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'cut-release.yml'


def workflow():
    return load_workflow(WORKFLOW)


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


# A file a shell line writes: the target of a redirect or of tee. A file
# descriptor target (2>&1) is no file.
WRITTEN = re.compile(r'(?:(?<![<>])>>?(?!&)|\btee\b(?:\s+-a)?)\s*(["\']?[^\s"\'|;&]+)')
OUTSIDE = ('/', '$RUNNER_TEMP/', '${RUNNER_TEMP}/', '$GITHUB_')


def written_files(script):
    """Every path a step's shell writes through a redirect or tee."""
    return [found.lstrip('"\'') for found in WRITTEN.findall(script)]


def test_the_scan_sees_each_way_a_step_writes_a_file():
    script = 'a | tee x.log\nb >y.log\nc >> "$GITHUB_OUTPUT"\nd 2>&1 | tee -a "z.log"\n'
    assert written_files(script) == ['x.log', 'y.log', '$GITHUB_OUTPUT', 'z.log']


def test_no_cut_step_writes_a_file_into_the_checkout():
    inside = [
        (step.get('name'), path)
        for step in prepare_of(workflow())['steps']
        for path in written_files(str(step.get('run', '')))
        if not path.startswith(OUTSIDE)
    ]
    assert inside == [], f'a cut step dirties the tree release.sh checks: {inside}'


def stub(directory, name, body):
    path = directory / name
    path.write_text('#!/usr/bin/env bash\n' + body, encoding='utf-8')
    path.chmod(0o755)


def test_the_release_step_keeps_the_tree_clean_and_reads_the_version(tmp_path):
    """The real step, with make and gh stubbed and a local origin.

    The make stub prints more than a pipe holds before it reads the tree, so
    tee has opened its log by then and the verdict does not depend on timing.
    """
    (step,) = [
        step
        for step in prepare_of(workflow())['steps']
        if step.get('name') == 'Release commit and PR'
    ]
    _, checkout = fixture(tmp_path)
    bin_dir = tmp_path / 'bin'
    runner_temp = tmp_path / 'runner-temp'
    bin_dir.mkdir()
    runner_temp.mkdir()
    status = tmp_path / 'status'
    calls = tmp_path / 'gh-calls'
    stub(
        bin_dir,
        'make',
        'echo "next version: 1.2.3"\n'
        "head -c 1000000 /dev/zero | tr '\\0' '\\n'\n"
        f'git status --porcelain >"{status}"\n',
    )
    stub(
        bin_dir,
        'gh',
        f'echo "$1 $2" >>"{calls}"\ncase "$*" in *.login) echo owner ;; *.id) echo 1 ;; esac\n',
    )
    result = run(
        ['bash', '--noprofile', '--norc', '-e', '-o', 'pipefail', '-c', step['run']],
        cwd=checkout,
        env_extra={
            'PATH': f'{bin_dir}{os.pathsep}{os.environ["PATH"]}',
            'RUNNER_TEMP': str(runner_temp),
            'BUMP': 'auto',
        },
    )
    assert result.returncode == 0, result.stdout[-2000:] + result.stderr
    assert status.read_text(encoding='utf-8') == ''
    assert list(runner_temp.iterdir()) == [], 'the step leaves its log behind'
    heads = git(checkout, 'ls-remote', '--heads', 'origin').stdout
    assert 'refs/heads/release/v1.2.3' in heads
    assert calls.read_text(encoding='utf-8').splitlines() == [
        'api user',
        'api user',
        'pr create',
        'pr merge',
    ]

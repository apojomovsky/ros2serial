# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The isolated package build runs on pull requests and in the nightly.

The 0.7.0 release rehearsal failed on every distro for a gen test that
reached outside its package and had merged two weeks earlier without any
signal: the isolated build ran only on a version tag or a rehearsal. ci.yml
now calls the reusable isolated-package-build.yml on every pull request, on
one distro, passing its plan selection for the steps inside to gate on, and
nightly.yml runs it on every pinned distro. release.yml keeps the tag gate.
These tests pin that contract from the workflow files, the plan map and the
required checks, and a deliberately failing staged build proves the leak
gate still fails a test that reads outside its package.
"""

import json
import shlex
import subprocess
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'tools'))

import ci_jobs
import required_checks

ROOT = Path(__file__).resolve().parent.parent
ISOLATED = ROOT / '.github' / 'workflows' / 'isolated-package-build.yml'
CI = ROOT / '.github' / 'workflows' / 'ci.yml'
NIGHTLY = ROOT / '.github' / 'workflows' / 'nightly.yml'
RELEASE = ROOT / '.github' / 'workflows' / 'release.yml'
SCRIPT = ROOT / 'scripts' / 'isolated-package-build.sh'

# The build scripts the isolated run uses besides the pinned images: the
# workflow resolves those from ci/versions.env, which already selects the
# full matrix, so only the scripts need their own selection.
ISOLATED_SCRIPTS = (
    'scripts/isolated-package-build.sh',
    'scripts/bridge-images.sh',
    'scripts/apt-install.sh',
)

# One released-package change per directory bloom builds alone.
RELEASED_PATHS = (
    'core/src/session.c',
    'cpp/include/r2s/r2s.hpp',
    'ports/arduino/r2s_arduino_port.cpp',
    'gen/tests/test_actions.py',
    'rosidl/r2s_rosidl/CMakeLists.txt',
    'bridge/r2s_bridge/src/session.cpp',
)


def workflow(path):
    assert path.is_file(), f'{path.name} is missing'
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def triggers(doc):
    return doc.get(True, doc.get('on'))


def test_the_reusable_workflow_takes_an_optional_single_distro():
    inputs = triggers(workflow(ISOLATED))['workflow_call']['inputs']
    assert inputs['only_distro']['type'] == 'string'
    assert inputs['only_distro']['default'] == ''
    assert inputs['selected']['type'] == 'string'
    assert inputs['selected']['default'] == '1'


def test_the_header_states_every_run_shape():
    text = ISOLATED.read_text(encoding='utf-8')
    assert 'pull request' in text, 'the header never says pull requests run it'
    assert 'one distro' in text, 'the header never says the pull request runs one distro'
    assert 'nightly' in text, 'the header never says the nightly runs it'
    assert 'every pinned distro' in text or 'every distro' in text, (
        'the header never says the nightly runs every distro'
    )
    assert 'release.yml' in text, 'the header never says the tag run gates the publish'


def test_the_pins_job_runs_one_distro_when_asked():
    text = ISOLATED.read_text(encoding='utf-8')
    assert 'inputs.only_distro' in text, 'the pins job ignores the single-distro input'
    assert 'unknown distro' in text, 'an unknown distro must fail with its name'


def test_ci_calls_the_isolated_build_on_every_pull_request():
    """The call itself always runs so its checks always report: a skipped
    reusable call reports only the bare caller name, never the inner jobs,
    so no ruleset could require either shape at once (#702)."""
    job = workflow(CI)['jobs']['isolated']
    assert 'plan' in (job['needs'] if isinstance(job['needs'], list) else [job['needs']])
    assert 'if' not in job, 'a skipped call would hide the required inner checks'
    assert 'isolated-package-build.yml' in str(job.get('uses', ''))
    assert (job.get('with') or {}).get('only_distro') == 'jazzy'
    assert 'continue-on-error' not in job, 'a red isolated build must fail the pull request'


def test_ci_passes_its_plan_selection_to_the_isolated_build():
    selected = str((workflow(CI)['jobs']['isolated'].get('with') or {}).get('selected'))
    assert 'needs.plan.outputs.full' in selected
    assert 'needs.plan.outputs.isolated' in selected
    assert 'github.event_name' in selected


def test_the_inner_build_gates_on_the_steps_not_the_job():
    """The called matrix job carries no job-level gate either: it would
    report the bare inner name instead of its distro legs (#702)."""
    called = workflow(ISOLATED)['jobs']['isolated']
    assert 'if' not in called, 'a skipped matrix job hides its legs'
    assert str((called.get('env') or {}).get('R2S_SELECTED')) == '${{ inputs.selected }}'
    steps = called.get('steps', [])
    assert steps, 'the isolated build has no steps to gate'
    for step in steps:
        assert step.get('if') == "env.R2S_SELECTED == '1'", (
            f'an ungated step runs the build on an unselected pull request: {step}'
        )


def test_the_inner_pins_job_never_gates():
    """The matrix needs the pins outputs to expand, so pins always runs."""
    assert 'if' not in workflow(ISOLATED)['jobs']['pins']


def test_the_required_set_names_the_isolated_inner_checks():
    """The ruleset requires both inner checks, so a red isolated build
    blocks the merge and a green push cannot drift past them."""
    names = required_checks.expected_checks(ROOT)
    assert {'isolated / pins', 'isolated / isolated (jazzy)'} <= names


def pins_filter():
    """The single-distro filter as the pins step ships it."""
    runs = runs_of(workflow(ISOLATED)['jobs']['pins'])
    start = runs.index("<<'EOF'\n") + len("<<'EOF'\n")
    end = runs.index('\nEOF', start)
    return runs[start:end]


def run_filter(only, matrix, images, tmp_path):
    pins_out = tmp_path / 'pins.out'
    pins_out.write_text(
        f'matrix={json.dumps(matrix)}\nimages={json.dumps(images)}\n',
        encoding='utf-8',
    )
    proc = subprocess.run(
        ['python3', '-', only, str(pins_out)],
        input=pins_filter(),
        capture_output=True,
        text=True,
    )
    return proc, pins_out


def test_the_pins_filter_runs_one_distro(tmp_path):
    distros = ['jazzy', 'lyrical', 'rolling']
    proc, pins_out = run_filter(
        'jazzy',
        {'distro': distros},
        {distro: f'ros:{distro}' for distro in distros},
        tmp_path,
    )
    assert proc.returncode == 0, proc.stderr
    entries = dict(
        line.partition('=')[0::2] for line in pins_out.read_text(encoding='utf-8').splitlines()
    )
    assert json.loads(entries['matrix']) == {'distro': ['jazzy']}
    assert json.loads(entries['images']) == {'jazzy': 'ros:jazzy'}


def test_the_pins_filter_fails_on_an_unknown_distro(tmp_path):
    proc, _ = run_filter('humble', {'distro': ['jazzy']}, {'jazzy': 'ros:jazzy'}, tmp_path)
    assert proc.returncode != 0
    assert 'unknown distro' in proc.stderr


def test_a_released_package_change_selects_the_isolated_build():
    for path in RELEASED_PATHS:
        chosen = ci_jobs.jobs_for(ci_jobs.select([path]))
        assert 'isolated' in chosen, f'{path} never runs the isolated build'


def test_the_isolated_scripts_select_the_isolated_build_without_the_full_matrix():
    for path in ISOLATED_SCRIPTS:
        selection = ci_jobs.select([path])
        assert 'isolated' in selection, f'{path} never selects the isolated build'
        assert ci_jobs.FULL not in selection, f'{path} selects the full matrix'


def test_a_prose_change_does_not_select_the_isolated_build():
    assert 'isolated' not in ci_jobs.select(['docs/00-design.md'])


def test_the_nightly_runs_the_isolated_build_on_every_distro():
    callers = [
        job
        for job in workflow(NIGHTLY)['jobs'].values()
        if 'isolated-package-build.yml' in str(job.get('uses', ''))
    ]
    assert len(callers) == 1, 'nightly.yml runs the isolated build no or twice'
    assert 'only_distro' not in (callers[0].get('with') or {}), (
        'the nightly must run every pinned distro, not one'
    )
    assert 'selected' not in (callers[0].get('with') or {}), (
        'the nightly must run the build, not skip its steps'
    )


def runs_of(job):
    return '\n'.join(str(step.get('run', '')) for step in job.get('steps', []))


def test_the_nightly_failure_reporter_waits_for_the_isolated_build():
    doc = workflow(NIGHTLY)
    reporters = [job for job in doc['jobs'].values() if 'report-nightly-failure' in runs_of(job)]
    assert len(reporters) == 1
    needs = reporters[0].get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    callers = [
        name
        for name in needs
        if 'isolated-package-build.yml' in str(doc['jobs'][name].get('uses', ''))
    ]
    assert len(callers) == 1, f'an isolated failure files no issue: {needs}'


def test_the_release_still_runs_the_full_isolated_build_on_a_tag():
    callers = [
        job
        for job in workflow(RELEASE)['jobs'].values()
        if 'isolated-package-build.yml' in str(job.get('uses', ''))
    ]
    assert len(callers) == 1
    assert 'only_distro' not in (callers[0].get('with') or {}), (
        'the tag run must keep every pinned distro'
    )
    assert 'selected' not in (callers[0].get('with') or {}), (
        'the tag run must run the build, not skip its steps'
    )


def test_every_script_the_isolated_run_uses_selects_it():
    """A helper the isolated run executes must select the isolated output,
    unless it already selects the full matrix: otherwise a change to it
    merges with no isolated signal, the way #1142 did."""
    runs = '\n'.join(
        str(step.get('run', ''))
        for job in workflow(ISOLATED)['jobs'].values()
        for step in job.get('steps', [])
    )
    named = ci_jobs._invoked(runs) | ci_jobs.reachable_scripts(SCRIPT.read_text(encoding='utf-8'))
    sources = ci_jobs.sections().get('isolated', [])
    uncovered = sorted(
        path
        for path in named
        if not any(ci_jobs.glob_match(pattern, path) for pattern in ci_jobs.SHARED)
        and not ci_jobs.covers(sources, path)
    )
    assert not uncovered, 'the isolated task lists none of: ' + ', '.join(uncovered)


def gate_function():
    """The leak gate as the script ships it, for the fixture to run."""
    text = SCRIPT.read_text(encoding='utf-8')
    start = text.index('assert_no_checkout_references() {')
    end = text.index('\n}\n', start) + len('\n}\n')
    return text[start:end]


def run_gate(root, prefix, name, directory, stage):
    driver = (
        f'root={shlex.quote(str(root))}\n'
        f'prefix={shlex.quote(str(prefix))}\n'
        + gate_function()
        + f'\nassert_no_checkout_references {shlex.quote(name)} '
        f'{shlex.quote(directory)} {shlex.quote(str(stage))}\n'
    )
    return subprocess.run(['bash', '-c', driver], capture_output=True, text=True)


def test_the_gate_fails_a_staged_test_reading_outside_its_package(tmp_path):
    """The #1142 shape: a staged gen test reaches into the checkout core,
    so its log names a checkout path and the gate must fail the package."""
    stage = tmp_path / 'stage'
    (stage / 'build').mkdir(parents=True)
    (stage / 'log').mkdir()
    prefix = tmp_path / 'prefix'
    prefix.mkdir()
    (prefix / 'setup.bash').write_text('# clean install\n', encoding='utf-8')
    (stage / 'log' / 'pytest.log').write_text(
        f'FAILED gen/tests/test_sketch.py - FileNotFoundError: {ROOT}/core/src/session.c\n',
        encoding='utf-8',
    )
    proc = run_gate(ROOT, prefix, 'r2s_gen', 'gen', stage)
    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert 'r2s_gen reaches outside its staged copy' in proc.stderr


def test_the_gate_passes_a_staged_build_with_only_staged_paths(tmp_path):
    stage = tmp_path / 'stage'
    (stage / 'build').mkdir(parents=True)
    (stage / 'log').mkdir()
    prefix = tmp_path / 'prefix'
    prefix.mkdir()
    (prefix / 'setup.bash').write_text('# clean install\n', encoding='utf-8')
    (stage / 'build' / 'CMakeCache.txt').write_text(
        'staged: isolated/r2s_gen/src/gen/CMakeLists.txt\n', encoding='utf-8'
    )
    proc = run_gate(ROOT, prefix, 'r2s_gen', 'gen', stage)
    assert proc.returncode == 0, proc.stdout + proc.stderr

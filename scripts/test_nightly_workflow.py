# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The nightly and release workflows run what is too long for a PR.

The e2e isolation pairs left the SCRIPTS scope for their own pull
request job in ci.yml, beside the long fuzzing that stays in the
reusable workflow. nightly.yml calls it on schedule and files an
issue when the scheduled run fails; release.yml calls it on a tag before
anything is published. These tests pin that contract from the files.
"""

import json
import os
import re
import subprocess
from collections import defaultdict
from pathlib import Path

from repo_fixtures import load_workflow

ROOT = Path(__file__).resolve().parent.parent
CI = ROOT / '.github' / 'workflows' / 'ci.yml'
JOBS = ROOT / '.github' / 'workflows' / 'nightly-jobs.yml'
NIGHTLY = ROOT / '.github' / 'workflows' / 'nightly.yml'
RELEASE = ROOT / '.github' / 'workflows' / 'release.yml'


def workflow(path):
    return load_workflow(path)


def triggers(doc):
    return doc.get(True, doc.get('on'))


def steps_of(doc, name):
    return doc['jobs'][name]['steps']


def test_the_nightly_jobs_are_reusable_and_trigger_on_nothing():
    assert set(triggers(workflow(JOBS))) == {'workflow_call'}


def test_the_long_fuzzing_runs_unless_the_caller_turns_it_off():
    doc = workflow(JOBS)
    fuzz = triggers(doc)['workflow_call']['inputs']['fuzz']
    assert (fuzz['type'], fuzz['default']) == ('boolean', True)
    assert doc['jobs']['fuzz-long'].get('if') == '${{ inputs.fuzz }}'


def test_the_scheduled_nightly_keeps_the_long_fuzzing():
    for job in workflow(NIGHTLY)['jobs'].values():
        if 'nightly-jobs.yml' in str(job.get('uses', '')):
            assert (job.get('with') or {}).get('fuzz', True) is True


def test_the_reusable_workflow_holds_fuzzing_soak_mutation_big_endian_pic_sim_and_model():
    assert set(workflow(JOBS)['jobs']) == {
        'fuzz-long',
        'soak',
        'mutation',
        'mutation-report',
        'big-endian',
        'pic-sim',
        'model',
    }


def test_the_reusable_workflow_has_no_tsan_input_or_leg():
    """The TSan leg is a required ci.yml job, not a reusable leg (#942)."""
    doc = workflow(JOBS)
    assert 'tsan' not in triggers(doc)['workflow_call']['inputs']
    assert 'bridge-tsan' not in doc['jobs']


def tsan_job():
    return workflow(CI)['jobs']['bridge-tsan']


def test_the_scheduled_nightly_passes_no_tsan_input():
    for job in workflow(NIGHTLY)['jobs'].values():
        if 'nightly-jobs.yml' in str(job.get('uses', '')):
            assert 'tsan' not in (job.get('with') or {})


def test_pr_ci_passes_no_tsan_input():
    job = ci_nightly_call()
    assert 'tsan' not in (job.get('with') or {})


def test_the_release_call_passes_no_tsan_input():
    calls = [
        job
        for job in workflow(RELEASE)['jobs'].values()
        if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert len(calls) == 1
    assert 'tsan' not in (calls[0].get('with') or {})


def test_the_tsan_leg_is_required():
    assert 'continue-on-error' not in tsan_job()


def test_the_tsan_leg_needs_the_plan_and_runs_on_the_bridge_scope():
    job = tsan_job()
    needs = job.get('needs', [])
    assert 'plan' in (needs if isinstance(needs, list) else [needs])
    condition = str(job.get('if', ''))
    assert 'needs.plan.outputs.full' in condition
    assert 'needs.plan.outputs.bridge' in condition


def test_the_tsan_leg_runs_the_threaded_bridge_tests_in_the_dev_image():
    steps = tsan_job()['steps']
    assert any('./.github/actions/dev-image' in str(step.get('uses', '')) for step in steps)
    runs = [step for step in steps if 'make test BRIDGE=1' in str(step.get('run', ''))]
    assert len(runs) == 1
    assert str(runs[0].get('env', {}).get('R2S_SANITIZE')) == 'thread'


def test_make_forwards_the_tsan_switch_into_the_image():
    assert 'R2S_SANITIZE' in pass_vars(), 'make drops R2S_SANITIZE before the container'


def model_job():
    return workflow(JOBS)['jobs']['model']


def test_the_model_leg_runs_unless_the_caller_turns_it_off():
    doc = workflow(JOBS)
    model = triggers(doc)['workflow_call']['inputs']['model']
    assert (model['type'], model['default']) == ('boolean', True)
    assert doc['jobs']['model'].get('if') == '${{ inputs.model }}'


def test_the_scheduled_nightly_keeps_the_model_leg():
    for job in workflow(NIGHTLY)['jobs'].values():
        if 'nightly-jobs.yml' in str(job.get('uses', '')):
            assert (job.get('with') or {}).get('model', True) is True


def test_pr_ci_turns_the_model_leg_off():
    job = ci_nightly_call()
    assert (job.get('with') or {}).get('model') is False


def test_the_release_call_skips_the_model_leg():
    calls = [
        job
        for job in workflow(RELEASE)['jobs'].values()
        if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert len(calls) == 1
    assert (calls[0].get('with') or {}).get('model') is False


def test_the_model_leg_runs_the_session_model_scaled_in_the_dev_image():
    steps = model_job()['steps']
    assert any('./.github/actions/dev-image' in str(step.get('uses', '')) for step in steps)
    runs = [
        step for step in steps if 'gen/tests/test_session_model.py' in str(step.get('run', ''))
    ]
    assert len(runs) == 1
    assert str(runs[0].get('env', {}).get('R2S_MODEL_EXAMPLES')) == '3000'


def test_the_model_leg_prints_a_fresh_seed_for_replay():
    body = ' '.join(str(step.get('run', '')) for step in model_job()['steps'])
    assert 'R2S_MODEL_SEED' in body
    assert 'GITHUB_STEP_SUMMARY' in body


def test_make_forwards_the_model_switches_into_the_image():
    forwarded = pass_vars()
    assert 'R2S_MODEL_EXAMPLES' in forwarded, 'make drops R2S_MODEL_EXAMPLES'
    assert 'R2S_MODEL_SEED' in forwarded, 'make drops R2S_MODEL_SEED'


def test_the_isolation_job_lives_in_ci_not_the_reusable_workflow():
    assert 'e2e-isolation' in workflow(CI)['jobs']
    assert 'e2e-isolation' not in workflow(JOBS)['jobs']


def test_the_soak_runs_only_when_the_caller_asks_for_it():
    doc = workflow(JOBS)
    soak = triggers(doc)['workflow_call']['inputs']['soak']
    assert (soak['type'], soak['default']) == ('boolean', False)
    assert doc['jobs']['soak'].get('if') == '${{ inputs.soak }}'


def test_the_scheduled_nightly_runs_the_soak():
    for job in workflow(NIGHTLY)['jobs'].values():
        if 'nightly-jobs.yml' in str(job.get('uses', '')):
            assert (job.get('with') or {}).get('soak', False) is True


def test_pr_ci_never_runs_the_soak():
    job = ci_nightly_call()
    assert (job.get('with') or {}).get('soak') is False


def ci_nightly_call():
    calls = {
        name: job
        for name, job in workflow(CI)['jobs'].items()
        if 'nightly-jobs.yml' in str(job.get('uses', ''))
    }
    assert len(calls) == 1, f'ci.yml should call nightly-jobs.yml once: {sorted(calls)}'
    return next(iter(calls.values()))


def test_pr_ci_runs_the_isolation_job_only_when_the_plan_selects_nightly():
    """The 33 minute isolation pairs stay off the PR critical path: a pull
    request runs them only when the map selects the nightly scope, never
    through the full matrix."""
    job = workflow(CI)['jobs']['e2e-isolation']
    needs = job['needs'] if isinstance(job['needs'], list) else [job['needs']]
    assert 'plan' in needs
    condition = str(job.get('if', ''))
    assert 'needs.plan.outputs.nightly' in condition
    assert 'needs.plan.outputs.full' not in condition


def test_the_isolation_job_still_runs_on_master_and_dispatch():
    """Master pushes and manual runs keep the full matrix, isolation included."""
    condition = str(workflow(CI)['jobs']['e2e-isolation'].get('if', ''))
    assert "github.event_name == 'workflow_dispatch'" in condition
    assert "github.event_name == 'push'" in condition


def test_the_isolation_job_keeps_its_sixty_minute_budget():
    job = workflow(CI)['jobs']['e2e-isolation']
    assert job['timeout-minutes'] >= 60, (
        f'isolation needs 60 minutes, has {job["timeout-minutes"]}'
    )


def test_pr_ci_runs_the_nightly_caller_for_the_fuzz_long_label():
    job = ci_nightly_call()
    condition = str(job.get('if', ''))
    assert "contains(github.event.pull_request.labels.*.name, 'fuzz-long')" in condition


def test_the_nightly_caller_ignores_the_plan_nightly_scope():
    job = ci_nightly_call()
    condition = str(job.get('if', ''))
    assert 'needs.plan.outputs.nightly' not in condition


def test_pr_ci_leaves_out_the_long_fuzzing_without_the_label():
    job = ci_nightly_call()
    assert 'timeout-minutes' not in job
    fuzz = (job.get('with') or {}).get('fuzz')
    assert str(fuzz).strip() == (
        "${{ (github.event_name != 'pull_request' && needs.plan.outputs.fuzz == '1')"
        " || (github.event_name == 'pull_request'"
        " && contains(github.event.pull_request.labels.*.name, 'fuzz-long')) }}"
    )


def test_the_release_call_skips_the_long_fuzzing():
    calls = [
        job
        for job in workflow(RELEASE)['jobs'].values()
        if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert len(calls) == 1
    assert (calls[0].get('with') or {}).get('fuzz') is False


def test_fuzz_long_keeps_its_half_hour_per_target():
    steps = steps_of(workflow(JOBS), 'fuzz-long')
    assert any('make test FUZZ=1' in str(step.get('run', '')) for step in steps)
    envs = [step.get('env', {}) or {} for step in steps]
    assert any(str(env.get('R2S_FUZZ_SECONDS')) == '1800' for env in envs)


def test_fuzz_long_publishes_its_per_target_timings():
    """The job shows where the time went: each fuzz script records its
    per-target wall times as the target finishes, and an always-on step
    prints the report to the summary, so a timed-out run still names the
    completed targets beside the missing ones."""
    steps = steps_of(workflow(JOBS), 'fuzz-long')
    summaries = [
        step
        for step in steps
        if 'fuzz-timings.md' in str(step.get('run', ''))
        and 'GITHUB_STEP_SUMMARY' in str(step.get('run', ''))
    ]
    assert len(summaries) == 1, 'no timings report on the long fuzzing job'
    assert summaries[0].get('if') == 'always()', 'a timeout skips the timings report'
    uploads = [
        step
        for step in steps
        if 'upload-artifact' in str(step.get('uses', ''))
        and 'fuzz-timings' in str(step.get('with', {}).get('name', ''))
    ]
    assert len(uploads) == 1, 'no timings artifact on the long fuzzing job'
    assert uploads[0].get('if') == 'always()', 'a timeout skips the timings upload'


def test_the_isolation_job_runs_the_nightly_scope_with_both_envs():
    steps = steps_of(workflow(CI), 'e2e-isolation')
    assert any('./.github/actions/dev-image' in str(step.get('uses', '')) for step in steps)
    runs = [step for step in steps if 'make test NIGHTLY=1' in str(step.get('run', ''))]
    assert len(runs) == 1
    env = runs[0].get('env', {})
    assert str(env.get('R2S_E2E_SKIP')) == 'test_scenario_8_posix'
    assert str(env.get('R2S_SYNC_BOUND_NS')) == '5000000'


def test_the_isolation_job_collects_section_logs_on_any_outcome():
    steps = steps_of(workflow(CI), 'e2e-isolation')
    collects = [
        step for step in steps if 'scripts/collect-isolation-logs.sh' in str(step.get('run', ''))
    ]
    assert len(collects) == 1
    assert collects[0].get('if') == 'always()'
    uploads = [step for step in steps if 'upload-artifact' in str(step.get('uses', ''))]
    assert len(uploads) == 1
    assert uploads[0].get('if') == 'always()'
    assert 'isolation' in str(uploads[0].get('with', {}).get('name', ''))


def test_ci_e2e_posix_keeps_the_shared_host_bound():
    runs = ' '.join(str(step.get('run', '')) for step in steps_of(workflow(CI), 'e2e-posix'))
    assert 'make test E2E=posix' in runs
    envs = [step.get('env', {}) or {} for step in steps_of(workflow(CI), 'e2e-posix')]
    assert any(str(env.get('R2S_SYNC_BOUND_NS')) == '5000000' for env in envs)


def strict_sync_job():
    """The nightly lone suite judging scenario 8 against the strict 1 ms."""
    matches = {}
    for name, job in workflow(NIGHTLY)['jobs'].items():
        runs = [
            step
            for step in job.get('steps', [])
            if 'make test E2E=posix' in str(step.get('run', ''))
        ]
        if runs:
            matches[name] = (job, runs)
    assert len(matches) == 1, f'nightly.yml should run one lone E2E=posix suite: {sorted(matches)}'
    return next(iter(matches.values()))


def test_nightly_runs_a_lone_strict_sync_suite():
    job, runs = strict_sync_job()
    assert any('./.github/actions/dev-image' in str(step.get('uses', '')) for step in job['steps'])
    assert len(runs) == 1
    env = runs[0].get('env', {})
    assert str(env.get('R2S_SYNC_BOUND_NS')) == '1000000'


def test_the_strict_suite_runs_once_and_uploads_its_flakes():
    """One flaky window must not turn the default branch red: the lone
    suite runs once and the runner reruns a failed scenario once, so the
    failure reporter below stays quiet on a recovered flake."""
    job, runs = strict_sync_job()
    assert len(runs) == 1
    body = str(runs[0].get('run', ''))
    assert 'make test E2E=posix' in body, body
    assert 'for attempt in' not in body, body
    assert job.get('timeout-minutes', 0) >= 60, (
        f'the strict suite needs its headroom: {job.get("timeout-minutes")}'
    )
    uploads = [step for step in job['steps'] if 'upload-artifact' in str(step.get('uses', ''))]
    assert len(uploads) == 1
    assert uploads[0].get('if') == 'always()'
    assert 'flakes.txt' in str(uploads[0].get('with', {}).get('path', ''))


def list_file_entries(name):
    """Scenario file names from a legs list file, minus comments and blanks."""
    lines = (ROOT / 'tests' / 'e2e' / name).read_text(encoding='utf-8').splitlines()
    return {line for line in lines if line and not line.startswith('#')}


def test_the_lone_strict_suite_runs_only_scenario_8():
    job, runs = strict_sync_job()
    assert 'make test NIGHTLY=1' not in ' '.join(str(step.get('run', '')) for step in job['steps'])
    env = runs[0].get('env', {})
    skipped = set(str(env.get('R2S_E2E_SKIP', '')).split())
    # Every leg list the posix suite can read, so the lone suite skips all of
    # them but the sync scenario it judges.
    runnable = {
        name
        for list_name in ('scenarios.list', 'scenarios-short.list')
        for name in list_file_entries(list_name)
    }
    assert 'test_scenario_8_posix' in runnable
    assert skipped == runnable - {'test_scenario_8_posix'}


def ci_e2e_jobs():
    """The push e2e jobs and the suite command each one runs."""
    return {
        'e2e-posix': 'make test E2E=posix',
        'e2e-avr': 'make test E2E=avr',
    }


def test_the_push_e2e_jobs_run_once_and_upload_their_flakes():
    """The push suites flake under load the way the nightly strict suite
    does, so each runs once and the runner reruns a failed scenario once,
    while a real regression fails both attempts and stays red."""
    doc = workflow(CI)
    for name, command in ci_e2e_jobs().items():
        job = doc['jobs'][name]
        runs = [step for step in job.get('steps', []) if command in str(step.get('run', ''))]
        assert len(runs) == 1, f'{name} should run one E2E suite: {runs!r}'
        body = str(runs[0].get('run', ''))
        assert 'for attempt in' not in body, (name, body)
        assert job.get('timeout-minutes', 0) >= 60, (
            f'{name} needs its headroom: {job.get("timeout-minutes")}'
        )
        uploads = [
            step for step in job.get('steps', []) if 'upload-artifact' in str(step.get('uses', ''))
        ]
        flakes = [
            step for step in uploads if 'flakes.txt' in str(step.get('with', {}).get('path', ''))
        ]
        assert len(flakes) == 1, f'{name} should upload one flakes record: {uploads!r}'
        condition = str(flakes[0].get('if', ''))
        assert 'always()' in condition, f'{name} loses its flakes record on a red job'
        if 'R2S_SELECTED' in str(job.get('env', '')):
            assert 'R2S_SELECTED' in condition, f'{name} uploads flakes for unselected legs'


def scenario_log_uploads(doc, name):
    """The scenario-log uploads of a push e2e job, if any."""
    return [
        step
        for step in doc['jobs'][name].get('steps', [])
        if 'upload-artifact' in str(step.get('uses', ''))
        and 'scenario-logs' in str(step.get('with', {}).get('path', ''))
    ]


def test_the_push_e2e_jobs_upload_scenario_logs_on_failure_named_per_leg():
    """A red e2e job keeps its per-scenario logs, so the 30-line tail is
    not the only record: each leg uploads its own scenario-logs dir."""
    doc = workflow(CI)
    posix = scenario_log_uploads(doc, 'e2e-posix')
    assert len(posix) == 1, f'e2e-posix should upload one scenario-logs dir: {posix!r}'
    name = str(posix[0].get('with', {}).get('name', ''))
    assert 'distro' in name and 'rmw' in name, f'scenario logs must name the leg: {name!r}'
    assert 'scenario-logs' in str(posix[0].get('with', {}).get('path', ''))
    condition = str(posix[0].get('if', ''))
    assert 'failure()' in condition, 'scenario logs upload only on a red job'
    assert 'always()' not in condition, 'scenario logs must not upload on a green job'
    assert 'R2S_SELECTED' in condition, 'unselected legs must not upload scenario logs'
    avr = scenario_log_uploads(doc, 'e2e-avr')
    assert len(avr) == 1, f'e2e-avr should upload one scenario-logs dir: {avr!r}'
    assert 'scenario-logs' in str(avr[0].get('with', {}).get('path', ''))
    assert 'failure()' in str(avr[0].get('if', ''))


def pass_vars():
    """The variables make forwards into the dev image, one per list line."""
    return (ROOT / 'scripts' / 'pass-vars.list').read_text().split()


def test_make_forwards_the_nightly_scope_and_its_env():
    for var in ('NIGHTLY', 'R2S_E2E_SKIP', 'R2S_SYNC_BOUND_NS'):
        assert var in pass_vars(), f'make drops {var} before the container'


def test_the_soak_job_runs_the_soak_scope_for_two_hours():
    steps = steps_of(workflow(JOBS), 'soak')
    assert any('./.github/actions/dev-image' in str(step.get('uses', '')) for step in steps)
    runs = [step for step in steps if 'make test SOAK=1' in str(step.get('run', ''))]
    assert len(runs) == 1
    assert str(runs[0].get('env', {}).get('R2S_SOAK_SECONDS')) == '7200'


def test_make_forwards_the_soak_scope_and_its_env():
    for var in ('SOAK', 'R2S_SOAK_SECONDS', 'R2S_SOAK_BACKENDS'):
        assert var in pass_vars(), f'make drops {var} before the container'


def test_nightly_calls_the_reusable_workflow_on_schedule():
    doc = workflow(NIGHTLY)
    on = triggers(doc)
    assert on['schedule'] == [{'cron': '0 3 * * *'}]
    assert 'workflow_dispatch' in on
    assert any('nightly-jobs.yml' in str(job.get('uses', '')) for job in doc['jobs'].values())


def nightly_reporter():
    """The single job that files an issue when the scheduled nightly fails."""
    doc = workflow(NIGHTLY)
    reporters = []
    for job in doc['jobs'].values():
        runs = '\n'.join(str(step.get('run', '')) for step in job.get('steps', []))
        if 'report-nightly-failure' in runs:
            reporters.append(job)
    assert len(reporters) == 1, f'nightly.yml should hold one failure reporter: {reporters!r}'
    return doc, reporters[0]


def test_a_failed_scheduled_nightly_files_one_issue_per_failing_job():
    doc, reporter = nightly_reporter()
    assert reporter['permissions'].get('issues') == 'write'
    condition = str(reporter.get('if', ''))
    assert 'failure()' in condition and 'schedule' in condition


def test_a_cancelled_scheduled_job_files_one_issue_per_cancelled_job():
    """A job cancelled by its timeout (#1125) must file a ticket the same
    way a failed job does: the reporter runs on cancelled as well as on
    failure, and the script selects cancelled conclusions beside failed."""
    doc, reporter = nightly_reporter()
    condition = str(reporter.get('if', ''))
    assert 'cancelled()' in condition, f'the reporter stays quiet on a timeout: {condition}'
    script = (ROOT / 'scripts' / 'report-nightly-failure.sh').read_text(encoding='utf-8')
    assert 'cancelled' in script
    assert 'Nightly $name cancelled' in script
    needs = reporter.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert any('nightly-jobs.yml' in str(doc['jobs'][need].get('uses', '')) for need in needs)
    assert 'e2e-sync-strict' in needs, (
        f'a strict suite that fails both attempts must still file an issue, needs: {needs}'
    )
    runs = '\n'.join(str(step.get('run', '')) for step in reporter['steps'])
    assert 'GITHUB_RUN_ID' in runs
    envs = [step.get('env', {}) or {} for step in reporter['steps']]
    assert any(str(env.get('GH_REPO')) == '${{ github.repository }}' for env in envs)


def test_the_nightly_reporter_names_each_failed_job_and_quotes_its_failure_lines():
    """Distinct failures stay apart: each failed job gets its own titled
    issue, naming the job and quoting the lines the run failed on."""
    script = (ROOT / 'scripts' / 'report-nightly-failure.sh').read_text(encoding='utf-8')
    assert 'gh run view' in script
    assert '--log-failed' in script
    assert 'e2e-failure' in script
    assert 'Nightly' in script and 'failed' in script
    assert 'Nightly $name failed' in script
    assert 'conclusion' in script
    assert '.title == $title' in script
    assert 'Failure lines:' in script
    assert 'needs-triage' in script
    assert 'gh issue comment' in script
    assert 'gh issue create' in script


def mutation_job():
    return workflow(JOBS)['jobs']['mutation']


def test_the_mutation_job_runs_unless_the_caller_turns_it_off():
    doc = workflow(JOBS)
    mutation = triggers(doc)['workflow_call']['inputs']['mutation']
    assert (mutation['type'], mutation['default']) == ('boolean', True)
    assert doc['jobs']['mutation'].get('if') == '${{ inputs.mutation }}'


def test_the_mutation_job_runs_one_leg_per_suite():
    """The four suites together outgrew one two hour budget (#1125), and
    the generator then outgrew its own leg (#1234), so the job is a matrix
    with one leg per suite, and three for the generator, instead of a
    longer timeout."""
    matrix = mutation_job().get('strategy', {}).get('matrix', {})
    assert {entry['suite'] for entry in matrix.get('include', [])} == {
        'core',
        'bridge',
        'cpp',
        'gen-1',
        'gen-2',
        'gen-3',
    }


def test_the_mutation_legs_do_not_fail_fast():
    """One suite failing must not cancel the other legs: every score
    and wall time still lands in the merged report beside the failure."""
    assert mutation_job().get('strategy', {}).get('fail-fast') is False


def test_each_mutation_leg_runs_only_its_own_suite():
    """Each leg hands its own matrix suite to the script with the exact
    value, not just the flag: -e without matrix.suite would still measure
    every suite in every leg (#1129)."""
    runs = [
        str(step.get('run', ''))
        for step in mutation_job()['steps']
        if 'scripts/run-mutation.sh' in str(step.get('run', ''))
    ]
    assert len(runs) == 1, f'one step should run the mutation script: {runs!r}'
    assert '-e R2S_MUTATION_SUITE=${{ matrix.suite }}' in runs[0], (
        'no leg passes its own matrix suite to scripts/run-mutation.sh'
    )


def test_the_mutation_docker_run_forwards_the_suite_into_the_container():
    """Step env never crosses the docker boundary on its own: the suite
    travels on the run line and nowhere else, so a suite left in step env
    would silently measure all four suites in every leg (#1129)."""
    steps = [
        step
        for step in mutation_job()['steps']
        if 'scripts/run-mutation.sh' in str(step.get('run', ''))
    ]
    assert len(steps) == 1, f'one step should run the mutation script: {steps!r}'
    assert 'R2S_MUTATION_SUITE' not in (steps[0].get('env', {}) or {}), (
        'a suite in step env never reaches the container and misleads the reader'
    )


def test_each_mutation_leg_has_its_own_ceiling():
    """One shared ceiling cannot fit a long gen leg beside a 7 second cpp
    suite (#1129): the matrix carries each leg its own limit,
    sized from the measured suite seconds with room to spare."""
    job = mutation_job()
    assert str(job.get('timeout-minutes', '')) == '${{ matrix.timeout }}'
    included = {
        entry['suite']: entry['timeout']
        for entry in job.get('strategy', {}).get('matrix', {}).get('include', [])
    }
    assert included == {
        'core': 45,
        'bridge': 60,
        'cpp': 40,
        'gen-1': 120,
        'gen-2': 120,
        'gen-3': 120,
    }


def test_each_mutation_leg_uploads_its_suite_artifact():
    uploads = [
        step for step in mutation_job()['steps'] if 'upload-artifact' in str(step.get('uses', ''))
    ]
    names = [str(step.get('with', {}).get('name', '')) for step in uploads]
    assert any('matrix.suite' in name for name in names), (
        f'no leg uploads a per-suite artifact: {names}'
    )


def report_job():
    return workflow(JOBS)['jobs']['mutation-report']


def test_the_mutation_report_job_merges_the_suite_legs():
    job = report_job()
    needs = job.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert 'mutation' in needs, f'the report job merges the matrix legs: {needs}'
    condition = str(job.get('if', ''))
    assert 'inputs.mutation' in condition, f'the report job skips the input: {condition}'


def test_the_mutation_report_job_runs_the_gated_triage_over_all_four_suites():
    runs = ' '.join(str(step.get('run', '')) for step in report_job()['steps'])
    assert 'scripts/mutation_triage.py' in runs
    assert '--gate' in runs
    assert '--timings' in runs
    assert '--mull' in runs and '--mutmut' in runs
    assert '--bridge' in runs and '--cpp' in runs


def test_the_mutation_report_merge_passes_only_the_results_it_has():
    """A leg that times out mid-suite uploads no result file: the merge
    passes only the files on disk, so the surviving legs still score and
    the missing suite reads no data instead of failing the merge."""
    runs = ' '.join(str(step.get('run', '')) for step in report_job()['steps'])
    for flag, name in (
        ('--mull', 'mull.json'),
        ('--mutmut', 'mutmut.json'),
        ('--bridge', 'bridge.json'),
        ('--cpp', 'cpp.json'),
    ):
        assert flag in runs, f'the merge never passes {flag}'
        guards = [line for line in runs.splitlines() if name in line and '-f ' in line]
        assert guards, f'the merge passes {name} without checking it exists'


def restore_layout_run():
    """The one step that restores the per-suite directory after the download."""
    steps = report_job()['steps']
    (download,) = [
        at for at, step in enumerate(steps) if 'download-artifact' in str(step.get('uses', ''))
    ]
    step = steps[download + 1]
    assert step.get('name') == 'Restore the suite directory of a lone leg'
    return step['run']


def test_a_lone_mutation_artifact_gets_its_suite_directory_back(tmp_path):
    """download-artifact drops the per-artifact directory when the pattern
    matches one artifact, so a night with one surviving leg would leave the
    merge no mutation-suite directory to read."""
    parts = tmp_path / 'mutation-parts'
    parts.mkdir()
    (parts / 'timings.json').write_text('{"gen": 5100}', encoding='utf-8')
    (parts / 'mutmut.json').write_text('{}', encoding='utf-8')
    subprocess.run(['bash', '-e', '-c', restore_layout_run()], cwd=tmp_path, check=True)
    assert [path.name for path in parts.iterdir()] == ['mutation-suite-gen']
    assert {path.name for path in (parts / 'mutation-suite-gen').iterdir()} == {
        'timings.json',
        'mutmut.json',
    }


def test_several_mutation_artifacts_keep_their_directories(tmp_path):
    """The usual night: every leg already sits in its own directory."""
    parts = tmp_path / 'mutation-parts'
    for suite in ('core', 'gen'):
        (parts / f'mutation-suite-{suite}').mkdir(parents=True)
        (parts / f'mutation-suite-{suite}' / 'timings.json').write_text('{}', encoding='utf-8')
    before = sorted(parts.rglob('*'))
    subprocess.run(['bash', '-e', '-c', restore_layout_run()], cwd=tmp_path, check=True)
    assert sorted(parts.rglob('*')) == before


def test_a_lone_generator_leg_keeps_its_part_in_its_directory(tmp_path):
    """The generator runs as several legs, so the restored directory names
    the leg that survived, the way its artifact does."""
    parts = tmp_path / 'mutation-parts'
    parts.mkdir()
    (parts / 'timings.json').write_text('{"gen-2": 1700}', encoding='utf-8')
    subprocess.run(['bash', '-e', '-c', restore_layout_run()], cwd=tmp_path, check=True)
    assert [path.name for path in parts.iterdir()] == ['mutation-suite-gen-2']


def merge_run():
    """The report job's merge step, the one that runs the triage script."""
    (run,) = [
        str(step['run'])
        for step in report_job()['steps']
        if 'mutation_triage.py' in str(step.get('run', ''))
    ]
    return run


JQ_SLURP_ADD = """#!/usr/bin/env python3
import json
import sys

assert sys.argv[1:3] == ['-s', 'add'], sys.argv
merged = {}
for path in sys.argv[3:]:
    merged.update(json.load(open(path)))
print(json.dumps(merged))
"""

MAKE_EXEC = """#!/bin/bash
[ "$1" = exec ] || exit 9
exec bash -c "${2#CMD=}"
"""


def merge_generator_legs(tmp_path, monkeypatch, legs):
    """Run the merge step itself over the artifacts of the given gen legs."""
    for name in ('scripts', 'tools', 'mutation'):
        (tmp_path / name).symlink_to(ROOT / name)
    # The runner carries jq and make reaches the dev image from there; this
    # test may run inside that image, which has no jq and no docker.
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    for name, body in (('jq', JQ_SLURP_ADD), ('make', MAKE_EXEC)):
        (bindir / name).write_text(body, encoding='utf-8')
        (bindir / name).chmod(0o755)
    monkeypatch.setenv('PATH', str(bindir), prepend=os.pathsep)
    for part in legs:
        leg = tmp_path / 'mutation-parts' / f'mutation-suite-gen-{part}'
        leg.mkdir(parents=True)
        (leg / 'timings.json').write_text(json.dumps({f'gen-{part}': 1000 + part}))
        mutant = f'r2s_gen.wire.x_width__mutmut_{part}'
        (leg / 'mutmut.json').write_text(
            json.dumps(
                {
                    'component': 'gen',
                    'part': part,
                    'parts': 3,
                    'mutants': [
                        {
                            'id': f'gen:gen/r2s_gen/wire.py:0:{mutant}',
                            'file': 'gen/r2s_gen/wire.py',
                            'line': 0,
                            'mutator': mutant,
                            'outcome': 'killed',
                        }
                    ],
                }
            )
        )
    result = subprocess.run(
        ['bash', '-e', '-c', merge_run()], cwd=tmp_path, capture_output=True, text=True
    )
    assert result.returncode == 0, result.stdout + result.stderr
    report = (tmp_path / 'mutation-report' / 'report.md').read_text(encoding='utf-8')
    return next(line for line in report.splitlines() if line.startswith('| gen |'))


def test_the_merge_scores_the_generator_over_all_its_legs(tmp_path, monkeypatch):
    row = merge_generator_legs(tmp_path, monkeypatch, (1, 2, 3))
    assert row == '| gen | 3 | 3 | 100% | 80% | ok | 1001 + 1002 + 1003 |'


def test_the_merge_names_a_generator_leg_that_left_no_result(tmp_path, monkeypatch):
    """A leg past its timeout uploads neither a result nor its seconds."""
    row = merge_generator_legs(tmp_path, monkeypatch, (1, 3))
    assert row == '| gen | 2 | 2 | 100% | 80% | incomplete: 2 of 3 parts | 1001 + 1003 |'


def test_the_mutation_report_job_publishes_the_merged_report():
    steps = report_job()['steps']
    downloads = [step for step in steps if 'download-artifact' in str(step.get('uses', ''))]
    assert any(
        'mutation-suite-' in str(step.get('with', {}).get('pattern', '')) for step in downloads
    ), 'the report job downloads no per-suite artifacts'
    uploads = [step for step in steps if 'upload-artifact' in str(step.get('uses', ''))]
    names = [str(step.get('with', {}).get('name', '')) for step in uploads]
    assert 'mutation-report' in names, f'no merged mutation-report artifact: {names}'
    assert 'GITHUB_STEP_SUMMARY' in ' '.join(str(step.get('run', '')) for step in steps)


def test_the_scheduled_nightly_keeps_the_mutation_job():
    for job in workflow(NIGHTLY)['jobs'].values():
        if 'nightly-jobs.yml' in str(job.get('uses', '')):
            assert (job.get('with') or {}).get('mutation', True) is True


def test_pr_ci_turns_the_mutation_job_off():
    job = ci_nightly_call()
    assert (job.get('with') or {}).get('mutation') is False


def test_the_release_call_skips_the_mutation_job():
    calls = [
        job
        for job in workflow(RELEASE)['jobs'].values()
        if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert len(calls) == 1
    assert (calls[0].get('with') or {}).get('mutation') is False


def test_the_mutation_job_builds_its_own_image():
    steps = mutation_job()['steps']
    assert any(
        str(step.get('with', {}).get('file', '')) == 'docker/mutation/Dockerfile' for step in steps
    )


def test_the_mutation_job_runs_the_mutation_script_and_publishes_a_report():
    """Each leg measures its suite and uploads it; the mutation-report job
    merges the legs into the summary and the mutation-report artifact."""
    runs = ' '.join(str(step.get('run', '')) for step in mutation_job()['steps'])
    assert 'scripts/run-mutation.sh' in runs
    assert any('upload-artifact' in str(step.get('uses', '')) for step in mutation_job()['steps'])
    report_runs = ' '.join(str(step.get('run', '')) for step in report_job()['steps'])
    assert 'GITHUB_STEP_SUMMARY' in report_runs


def test_the_mutation_report_uses_the_triage_script():
    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    assert 'scripts/mutation_triage.py' in runner


def bigendian_job():
    return workflow(JOBS)['jobs']['big-endian']


def test_the_big_endian_job_runs_unless_the_caller_turns_it_off():
    doc = workflow(JOBS)
    bigendian = triggers(doc)['workflow_call']['inputs']['bigendian']
    assert (bigendian['type'], bigendian['default']) == ('boolean', True)
    assert doc['jobs']['big-endian'].get('if') == '${{ inputs.bigendian }}'


def test_the_scheduled_nightly_keeps_the_big_endian_job():
    for job in workflow(NIGHTLY)['jobs'].values():
        if 'nightly-jobs.yml' in str(job.get('uses', '')):
            assert (job.get('with') or {}).get('bigendian', True) is True


def test_pr_ci_turns_the_big_endian_job_off():
    job = ci_nightly_call()
    assert (job.get('with') or {}).get('bigendian') is False


def test_pr_ci_turns_the_pic_sim_job_off():
    job = ci_nightly_call()
    assert (job.get('with') or {}).get('pic_sim') is False


def test_the_release_call_skips_the_big_endian_job():
    calls = [
        job
        for job in workflow(RELEASE)['jobs'].values()
        if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert len(calls) == 1
    assert (calls[0].get('with') or {}).get('bigendian') is False


def test_the_big_endian_task_builds_its_own_image():
    driver = (ROOT / 'scripts' / 'run-bigendian.sh').read_text(encoding='utf-8')
    assert 'docker build' in driver
    assert 'docker/bigendian/Dockerfile' in driver


def test_the_big_endian_job_runs_the_big_endian_task():
    steps = bigendian_job()['steps']
    assert any('scripts/install-task.py' in str(step.get('run', '')) for step in steps)
    runs = ' '.join(str(step.get('run', '')) for step in steps)
    assert 'task' in runs and 'bigendian' in runs


def test_the_big_endian_image_pins_its_toolchain():
    dockerfile = (ROOT / 'docker' / 'bigendian' / 'Dockerfile').read_text(encoding='utf-8')
    assert 'ARG QEMU_VERSION\n' in dockerfile
    assert 'ARG GCC_S390X_VERSION\n' in dockerfile
    assert 'ARG QEMU_VERSION=' not in dockerfile
    assert 'ARG GCC_S390X_VERSION=' not in dockerfile
    versions = (ROOT / 'ci' / 'versions.env').read_text(encoding='utf-8')
    assert 'QEMU_VERSION=' in versions
    assert 'GCC_S390X_VERSION=' in versions
    assert 'gcc-s390x-linux-gnu' in dockerfile and 'qemu-user' in dockerfile
    assert 'qemu-s390x --version' in dockerfile
    assert 's390x-linux-gnu-gcc -dumpfullversion' in dockerfile
    assert 'packages.ubuntu.com' in dockerfile


def test_the_big_endian_driver_forwards_the_python_pins():
    driver = (ROOT / 'scripts' / 'run-bigendian.sh').read_text(encoding='utf-8')
    for pin in ('PYTEST_VERSION', 'HYPOTHESIS_VERSION', 'PYYAML_VERSION', 'JSONSCHEMA_VERSION'):
        assert pin in driver
    assert 'ci/versions.env' in driver


def test_the_big_endian_image_provides_the_cxx_cross_compiler():
    dockerfile = (ROOT / 'docker' / 'bigendian' / 'Dockerfile').read_text(encoding='utf-8')
    assert 'g++-s390x-linux-gnu' in dockerfile
    assert 's390x-linux-gnu-g++ -dumpfullversion' in dockerfile


def test_the_make_reproducer_runs_the_big_endian_driver():
    makefile = (ROOT / 'Makefile').read_text(encoding='utf-8')
    assert 'scripts/run-bigendian.sh' in makefile


def test_the_big_endian_suite_runs_the_const_probe_outside_qemu():
    """The const-table probe is a host-interpreter script test: under the
    cross emulator qemu tries to run the host python as an s390x binary, so
    the suite runs the same check directly with the cross compiler and fails
    the leg when the probe passes."""
    suite = (ROOT / 'scripts' / 'bigendian-suite.sh').read_text(encoding='utf-8')
    assert 'params_const_check.py' in suite
    assert 'params_const_probe.c' in suite
    assert 's390x-linux-gnu-gcc' in suite
    assert '|| exit 1' in suite


def test_the_const_probe_stays_out_of_the_emulated_run():
    """The emulated ctest cannot execute the host python script, so the core
    suite registers the probe only when it is not cross-compiling. The guard
    names the emulator variable in full: the bare cross-compiling flag would
    also match it as a prefix."""
    text = (ROOT / 'core/tests/CMakeLists.txt').read_text(encoding='utf-8')
    assert 'CMAKE_CROSSCOMPILING_EMULATOR' in text


def test_the_mutation_run_declares_its_script_tests():
    """Script tests have no built binary on purpose: the runner holds them
    in one declared list instead of a special case per name."""
    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    assert 'params_const_rejected' in runner
    assert 'max_frame_warning' in runner


def script_test_allow_list():
    """Every script-driven ctest entry the mutation runner declares."""
    import re

    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    match = re.search(r'script_tests="([^"]+)"', runner)
    assert match, 'run-mutation.sh names no script_tests allow list'
    return [part for part in re.split(r'[|\s]+', match.group(1)) if part]


# Trees that register ctest entries but that no nightly stage builds. A tree
# missing from both the build and this list fails the tree check below.
UNBUILT_CTEST_TREES = ('cpp/CMakeLists.txt', 'ports/posix/CMakeLists.txt')


class UnreadableRegistration(AssertionError):
    """An add_test form the guard cannot classify; never skip it silently."""


def strip_cmake_comments(text):
    import re

    return re.sub(r'(?m)^\s*#.*$', '', text)


def call_arguments(text, command):
    """The argument text of every `command(...)` call, balancing parens."""
    import re

    calls = []
    for match in re.finditer(r'(?<![A-Za-z0-9_])' + command + r'\s*\(', text):
        depth, i = 1, match.end()
        while i < len(text) and depth:
            depth += {'(': 1, ')': -1}.get(text[i], 0)
            i += 1
        if depth:
            raise UnreadableRegistration(f'unbalanced {command}( call')
        calls.append(text[match.end() : i - 1])
    return calls


def ctest_registrations(text):
    """(name, has_binary) for each add_test in one CMake file.

    The name keeps its template text (`${name}.${fn}`). A command that is a
    target of an add_executable in the same file, compared as written, has a
    binary, so a templated entry is judged against the templated target.
    Anything else is binary-less when the command is a literal (an
    interpreter) and unreadable when it is a variable no add_executable
    names, or when the call is not the NAME .. COMMAND form."""
    import re

    text = strip_cmake_comments(text)
    targets = {call.split()[0].strip('"') for call in call_arguments(text, 'add_executable')}
    found = []
    for call in call_arguments(text, 'add_test'):
        words = call.split()
        if len(words) < 4 or words[0] != 'NAME' or words[2] != 'COMMAND':
            shown = ' '.join(words)[:80]
            raise UnreadableRegistration(f'add_test form not readable: add_test({shown})')
        name, head = words[1].strip('"'), words[3].strip('"')
        if head in targets:
            found.append((name, True))
        elif '$' in head and not re.fullmatch(r'\$\{CMAKE_[A-Z_]+\}', head):
            raise UnreadableRegistration(
                f'add_test({name}) runs {head}, which no add_executable names'
            )
        else:
            found.append((name, False))
    return found


def nightly_cmake_trees():
    """Every CMake file the nightly builds: the `cmake -S <dir>` roots of the
    two nightly drivers, followed through literal add_subdirectory calls."""
    import re

    roots = set()
    for script in ('run-mutation.sh', 'bigendian-suite.sh'):
        text = (ROOT / 'scripts' / script).read_text(encoding='utf-8')
        roots.update(re.findall(r'cmake\s+-S\s+([A-Za-z0-9_./-]+)', text))
    assert roots, 'the nightly drivers name no cmake -S root'
    files, seen, queue = [], set(), sorted(roots)
    while queue:
        rel = queue.pop()
        if rel in seen:
            continue
        seen.add(rel)
        path = ROOT / rel / 'CMakeLists.txt'
        assert path.is_file(), f'nightly builds {rel}, which has no CMakeLists.txt'
        files.append(path)
        body = strip_cmake_comments(path.read_text(encoding='utf-8'))
        for sub in call_arguments(body, 'add_subdirectory'):
            word = sub.split()[0].strip('"')
            assert re.fullmatch(r'[A-Za-z0-9_./-]+', word), (
                f'add_subdirectory({word}) in {rel} is not literal'
            )
            queue.append((Path(rel) / word).as_posix())
    return files


def test_every_binary_less_ctest_sits_on_the_allow_list():
    """A script-based ctest with no binary cannot reach master without a
    nightly decision: every entry the nightly trees register with no
    binary, templated names and helper functions included, must sit on the
    runner's declared allow list, and every allow list entry must name such
    an entry, so a new script test fails here until the big-endian and
    mutation paths account for it."""
    allow = script_test_allow_list()
    binary_less = []
    for path in nightly_cmake_trees():
        for name, has_binary in ctest_registrations(path.read_text(encoding='utf-8')):
            if not has_binary:
                binary_less.append((path, name))
    assert binary_less, 'no binary-less ctest entry found to guard'
    for path, name in binary_less:
        assert name in allow, f'{path.name} registers {name} with no binary outside the allow list'
    for entry in allow:
        assert any(name == entry for _, name in binary_less), (
            f'allow list entry {entry} names no binary-less test'
        )


def test_the_guard_flags_a_templated_test_with_no_binary_only():
    text = """
function(helper name source)
  add_executable(${name} "${source}")
  add_test(NAME ${name}.${fn} COMMAND ${name} ${fn})
endfunction()
function(script_helper name)
  add_test(NAME ${name}_script COMMAND Python3::Interpreter "${name}.py")
endfunction()
# add_test(NAME commented COMMAND Python3::Interpreter x)
add_test(NAME plain COMMAND ${CMAKE_COMMAND} -E true)
"""
    assert ctest_registrations(text) == [
        ('${name}.${fn}', True),
        ('${name}_script', False),
        ('plain', False),
    ]


def test_the_guard_fails_loudly_on_a_registration_it_cannot_read():
    import pytest

    for text in (
        'add_test(oldform exe)',
        'add_test(NAME x COMMAND ${tool} arg)',
        'add_test(NAME x COMMAND exe',
    ):
        with pytest.raises(UnreadableRegistration):
            ctest_registrations(text)


def test_every_tree_registering_ctest_entries_is_built_or_declared_unbuilt():
    """A new CMake tree with add_test cannot be missed silently: it is read
    by the nightly guard or listed once in UNBUILT_CTEST_TREES."""
    built = {p.relative_to(ROOT).as_posix() for p in nightly_cmake_trees()}
    registering = set()
    for pattern in ('CMakeLists.txt', '*.cmake'):
        for path in ROOT.rglob(pattern):
            rel = path.relative_to(ROOT)
            if any(part.startswith('.') or part.startswith('build') for part in rel.parts):
                continue
            if call_arguments(strip_cmake_comments(path.read_text(encoding='utf-8')), 'add_test'):
                registering.add(rel.as_posix())
    for rel in sorted(registering - built):
        assert rel in UNBUILT_CTEST_TREES, f'{rel} registers ctest entries no nightly stage builds'
    for rel in UNBUILT_CTEST_TREES:
        assert rel in registering, f'{rel} is listed as unbuilt but registers no ctest entry'
        assert rel not in built, f'{rel} is listed as unbuilt but the nightly builds it'


def test_every_allow_listed_probe_runs_outside_qemu():
    """Each allow-listed script test runs directly with the cross compiler
    in the big-endian suite: the emulated ctest cannot execute the host
    python, so the suite carries the same check the emulator guard leaves
    out."""
    import re

    allow = script_test_allow_list()
    core = (ROOT / 'core' / 'tests' / 'CMakeLists.txt').read_text(encoding='utf-8')
    suite = (ROOT / 'scripts' / 'bigendian-suite.sh').read_text(encoding='utf-8')
    for entry in allow:
        block = re.search(
            r'add_test\s*\(\s*NAME\s+' + re.escape(entry) + r'\b(.*?)(?:\)\s*$)',
            core,
            re.DOTALL | re.MULTILINE,
        )
        assert block, f'core/tests/CMakeLists.txt registers no {entry}'
        scripts = re.findall(r'([A-Za-z0-9_]+\.py)', block.group(1))
        assert scripts, f'{entry} names no script to run outside qemu'
        for script in scripts:
            assert script in suite, f'bigendian-suite.sh runs no {script} for {entry}'


def test_the_big_endian_suite_runs_the_max_frame_probe_outside_qemu():
    """The max-frame probe is a host-interpreter script test like the
    const-table probe: the suite runs the same check directly with the
    cross compiler and fails the leg when the probe passes."""
    suite = (ROOT / 'scripts' / 'bigendian-suite.sh').read_text(encoding='utf-8')
    assert 'max_frame_warning_check.py' in suite
    assert 'max_frame_warning_probe.c' in suite
    assert 's390x-linux-gnu-gcc' in suite
    assert '|| exit 1' in suite


def test_the_max_frame_probe_stays_out_of_the_emulated_run():
    """The emulated ctest cannot execute the host python script, so the
    max-frame probe registers only when no cross emulator is set, the
    same guard the const-table probe carries."""
    text = (ROOT / 'core' / 'tests' / 'CMakeLists.txt').read_text(encoding='utf-8')
    idx = text.find('max_frame_warning')
    assert idx != -1, 'core/tests/CMakeLists.txt registers no max_frame_warning'
    guard = text.rfind('CMAKE_CROSSCOMPILING_EMULATOR', 0, idx)
    assert guard != -1, 'max_frame_warning sits outside the emulator guard'


def test_the_mutation_image_resolves_the_mull_package_dependencies():
    dockerfile = (ROOT / 'docker' / 'mutation' / 'Dockerfile').read_text(encoding='utf-8')
    assert 'Mull-18-' in dockerfile and 'LLVM-' in dockerfile
    assert 'Mull-${MULL_VERSION}-ubuntu' in dockerfile
    assert 'apt-install.sh install' in dockerfile and 'dpkg -i' not in dockerfile


def fuzz_long_job():
    return workflow(JOBS)['jobs']['fuzz-long']


def test_the_mutation_run_gates_on_its_floors():
    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    assert '--gate' in runner


def test_the_mutation_run_measures_the_bridge_and_scores_it():
    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    assert 'mutation/bridge' in runner
    assert '--bridge' in runner


def test_the_mutation_run_measures_the_cpp_and_scores_it():
    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    assert 'mutation/cpp' in runner
    assert '--cpp' in runner


WIDENED_MUTATORS = [
    'cxx_and_to_or',
    'cxx_or_to_and',
    'cxx_xor_to_or',
    'cxx_bitwise_not_to_noop',
    'cxx_lshift_to_rshift',
    'cxx_rshift_to_lshift',
    'cxx_remove_negation',
    'cxx_minus_to_noop',
]


def test_the_mull_configs_name_the_widened_operators():
    for config in ('mull.yml', 'mutation/bridge/mull.yml', 'mutation/cpp/mull.yml'):
        text = (ROOT / config).read_text(encoding='utf-8')
        for mutator in WIDENED_MUTATORS:
            assert mutator in text, f'{config} names no {mutator}'


def test_the_bridge_harness_mutates_the_session():
    harness = (ROOT / 'mutation' / 'bridge' / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert 'src/session.cpp' in harness


def test_the_mutation_reporter_tolerates_surviving_mutants():
    """The reporter must not fail on survivors: gating belongs to the triage
    script's --gate, and a reporter that errors on any survivor would fail
    the nightly before the report is scored."""
    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    reporter_lines = [
        line for line in runner.splitlines() if line.strip().startswith('mull-reporter')
    ]
    assert reporter_lines, 'no mull-reporter call left in scripts/run-mutation.sh'
    assert all('--allow-surviving' in line for line in reporter_lines), reporter_lines


def test_the_mutation_enumeration_handles_ctest_hash_numbering():
    """ctest -N prints `  Test   #1: name`, never `Test 1: name`: the nightly
    mutation job died on `no test binaries found` until the enumeration
    matched the hash. Every Test-matching sed in the runner must parse it."""
    import re
    import subprocess

    runner = (ROOT / 'scripts' / 'run-mutation.sh').read_text(encoding='utf-8')
    sample = 'Test project /tmp/cb\n  Test   #1: test_foo.test_bar\n  Test #2: test_baz\n'
    exprs = [expr for expr in re.findall(r"sed -n '([^']*)'", runner) if 'Test' in expr]
    assert exprs, 'no Test enumeration left in scripts/run-mutation.sh'
    for expr in exprs:
        out = subprocess.run(
            ['sed', '-n', expr], input=sample, capture_output=True, text=True, check=False
        ).stdout
        assert 'test_foo.test_bar' in out, expr
        assert 'test_baz' in out, expr


def test_the_mutation_job_still_publishes_its_report_when_it_gates():
    """The gate lives in the mutation-report merge job now: it uploads the
    merged report and writes the summary even though the triage gate fails
    the step, so a below-floor score still leaves its report behind."""
    steps = report_job()['steps']
    assert any('upload-artifact' in str(step.get('uses', '')) for step in steps)
    assert 'GITHUB_STEP_SUMMARY' in ' '.join(str(step.get('run', '')) for step in steps)


def test_the_fuzz_long_job_measures_seed_corpus_coverage():
    steps = fuzz_long_job()['steps']
    coverage_runs = [
        step
        for step in steps
        if str((step.get('env', {}) or {}).get('R2S_FUZZ_COVERAGE')) == '1'
        and 'make test FUZZ=1' in str(step.get('run', ''))
    ]
    assert len(coverage_runs) == 1
    assert str(coverage_runs[0].get('env', {}).get('R2S_FUZZ_SECONDS')) == '0'
    assert 'tools/fuzz_coverage.py' in (ROOT / 'scripts' / 'fuzz.sh').read_text(encoding='utf-8')
    assert 'GITHUB_STEP_SUMMARY' in ' '.join(str(step.get('run', '')) for step in steps)


def test_the_fuzz_long_job_uploads_coverage_and_regression_artifacts():
    steps = fuzz_long_job()['steps']
    uploads = [
        str(step.get('with', {}).get('name', ''))
        for step in steps
        if 'upload-artifact' in str(step.get('uses', ''))
    ]
    assert any('coverage' in name for name in uploads)
    assert any('regression' in name or 'fuzz' in name for name in uploads)
    assert any(
        'R2S_FUZZ_ARTIFACTS_DIR' in str(step.get('env', {}) or {})
        for step in steps
        if 'make test FUZZ=1' in str(step.get('run', ''))
    )


def test_make_forwards_the_fuzz_coverage_and_artifacts_env():
    for var in ('R2S_FUZZ_COVERAGE', 'R2S_FUZZ_ARTIFACTS_DIR', 'R2S_FUZZ_SEED'):
        assert var in pass_vars(), f'make drops {var} before the container'


# The reusable workflow's callers grant the ceiling, and a called job asking
# for more makes the whole caller workflow invalid at startup, before any if
# runs. So every call has to grant what the called jobs request, even the
# ones the inputs turn off.
PERMISSION_RANK = {'none': 0, 'read': 1, 'write': 2}


def callers_of_reusable():
    """Every job in the repository that calls nightly-jobs.yml."""
    calls = []
    for path in sorted((ROOT / '.github' / 'workflows').glob('*.yml')):
        doc = workflow(path)
        for name, job in (doc.get('jobs') or {}).items():
            if 'nightly-jobs.yml' in str(job.get('uses', '')):
                calls.append((path, doc, name, job))
    return calls


def ceiling(doc, job):
    """What a call grants: its own block, since GitHub reads an empty one as none.

    A caller job that declares nothing would run under the repository default,
    which this repository cannot read offline, so the call states its scopes.
    """
    if 'permissions' not in job:
        return None
    return job['permissions'] or {}


def requests(doc, job):
    """The permissions a called job asks for: job level, else workflow level."""
    if 'permissions' in job:
        return job['permissions'] or {}
    return doc.get('permissions') or {}


def test_every_call_declares_the_permissions_it_grants():
    undeclared = [
        f'{path.name}.{name}'
        for path, doc, name, job in callers_of_reusable()
        if ceiling(doc, job) is None
    ]
    assert not undeclared, 'these calls leave their scopes to the repo default: ' + ', '.join(
        undeclared
    )


def test_every_caller_grants_what_the_called_jobs_request():
    callee = workflow(JOBS)
    asked = {name: requests(callee, job) for name, job in callee['jobs'].items()}
    shortfalls = []
    for path, doc, name, job in callers_of_reusable():
        granted = ceiling(doc, job)
        if granted is None:
            continue
        for called_name, wanted in asked.items():
            for scope, level in wanted.items():
                have = granted.get(scope, 'none')
                if PERMISSION_RANK[have] < PERMISSION_RANK[level]:
                    shortfalls.append(
                        f'{path.name}.{name} grants {scope}: {have} to '
                        f'{called_name}, which requests {level}'
                    )
    assert not shortfalls, 'a call grants less than the called job requests: ' + '; '.join(
        shortfalls
    )


def pic_sim_steps():
    return steps_of(workflow(JOBS), 'pic-sim')


def test_the_pic_sim_job_reads_the_package_registry():
    job = workflow(JOBS)['jobs']['pic-sim']
    permissions = requests(workflow(JOBS), job)
    assert permissions.get('contents') == 'read', permissions
    assert permissions.get('packages') == 'read', permissions


def login_index(steps):
    return [
        index
        for index, step in enumerate(steps)
        if 'docker login ghcr.io' in str(step.get('run', ''))
    ]


def test_the_pic_sim_job_logs_in_to_the_registry_before_the_run():
    steps = pic_sim_steps()
    logins = login_index(steps)
    assert len(logins) == 1, f'pic-sim should log in once: {logins}'
    runs = [str(step.get('run', '')) for step in steps]
    simulator = [index for index, run in enumerate(runs) if 'make pic-sim' in run]
    assert simulator, 'pic-sim does not run the simulator'
    assert logins[0] < simulator[0], 'the login must precede make pic-sim'


def test_the_login_uses_the_built_in_token_through_stdin():
    step = pic_sim_steps()[login_index(pic_sim_steps())[0]]
    login = str(step.get('run', ''))
    env = step.get('env') or {}
    assert env.get('GHCR_TOKEN') == '${{ github.token }}', env
    assert 'github.actor' in str(env.get('GHCR_USER', '')), env
    assert '$GHCR_TOKEN' in login, login
    assert '--password-stdin' in login, login
    assert '-p ' not in login and '--password ' not in login, login
    assert 'secrets.' not in login, login


def test_no_other_job_logs_in_to_the_registry():
    doc = workflow(JOBS)
    logins = defaultdict(list)
    for name, job in doc['jobs'].items():
        for step in job.get('steps', []):
            if 'docker login' in str(step.get('run', '')):
                logins[name].append(step)
    assert sorted(logins) == ['pic-sim'], f'only pic-sim logs in: {sorted(logins)}'


def test_the_bridge_mutation_harness_builds_every_source_the_session_links():
    """The session calls the shared wire reader, so the harness library must compile it."""
    harness = (ROOT / 'mutation' / 'bridge' / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert '${R2S_BRIDGE_DIR}/src/wire_reader.cpp' in harness


def test_the_bridge_mutation_harness_framing_library_matches_the_bridge_framing_library():
    """The harness compiles every core source core/framing does, so none can fail to link."""
    framing = (ROOT / 'core' / 'framing' / 'CMakeLists.txt').read_text(encoding='utf-8')
    harness = (ROOT / 'mutation' / 'bridge' / 'CMakeLists.txt').read_text(encoding='utf-8')
    for source in re.findall(r'\.\./src/(\w+\.c)\b', framing):
        assert f'${{R2S_CORE_DIR}}/src/{source}' in harness, source

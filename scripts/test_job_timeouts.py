# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Every CI job carries a timeout-minutes bound near its usual duration.

A hung job must fail with its logs instead of holding a runner until
GitHub's six hour default: #350 saw a SCRIPTS shard sit silent for 38
minutes. These tests pin the contract from the workflow files.
"""

import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = (
    ROOT / '.github' / 'workflows' / 'ci.yml',
    ROOT / '.github' / 'workflows' / 'nightly-jobs.yml',
    ROOT / '.github' / 'workflows' / 'release.yml',
    ROOT / '.github' / 'workflows' / 'isolated-package-build.yml',
)


def jobs_of(path):
    assert path.is_file(), f'{path.name} is missing'
    return yaml.safe_load(path.read_text(encoding='utf-8'))['jobs']


def test_every_job_sets_a_timeout():
    # A reusable workflow call takes no timeout-minutes of its own; the
    # called jobs carry theirs, which bound the call.
    missing = [
        f'{path.name}.{name}'
        for path in WORKFLOWS
        for name, job in jobs_of(path).items()
        if 'timeout-minutes' not in job and 'uses' not in job
    ]
    assert not missing, 'jobs without timeout-minutes: ' + ', '.join(missing)


# The long fuzzing and the soak are the jobs whose length is chosen, not
# observed: their bounds come from their targets or backends and seconds.
LONG_JOBS = {('nightly-jobs.yml', 'fuzz-long'), ('nightly-jobs.yml', 'soak')}


def test_reusable_workflow_calls_carry_no_timeout():
    timed_calls = [
        f'{path.name}.{name}'
        for path in WORKFLOWS
        for name, job in jobs_of(path).items()
        if 'uses' in job and 'timeout-minutes' in job
    ]
    assert not timed_calls, 'reusable calls with timeout-minutes: ' + ', '.join(timed_calls)


def job_timeouts(path, name, job):
    """Every ceiling a job can run under: the bound itself for a plain job,
    one per leg for a matrix job whose timeout names its include entries.
    A bare expression with no leg ceilings fails loudly instead of passing
    a comparison it cannot evaluate (#1129)."""
    timeout = job['timeout-minutes']
    if isinstance(timeout, str):
        entries = [
            entry['timeout']
            for entry in job.get('strategy', {}).get('matrix', {}).get('include', [])
            if 'timeout' in entry
        ]
        assert entries, f'{path.name}.{name} times out by expression with no leg ceilings'
        assert all(
            isinstance(entry, (int, float)) and not isinstance(entry, bool) for entry in entries
        ), f'{path.name}.{name} names a non-minute leg ceiling'
        return entries
    return [timeout]


def test_every_timeout_stays_within_two_hours():
    out_of_range = [
        f'{path.name}.{name}={value}'
        for path in WORKFLOWS
        for name, job in jobs_of(path).items()
        if (path.name, name) not in LONG_JOBS and 'timeout-minutes' in job
        for value in job_timeouts(path.name, name, job)
        if not (isinstance(value, (int, float)) and value <= 120)
    ]
    assert not out_of_range, 'timeout-minutes above 120: ' + ', '.join(out_of_range)


# Jobs that build nothing keep the small bound; everything else builds or
# pulls an image (see the rule comment in ci.yml). The plan reads the diff
# and both image resolvers only print the pinned images: none pulls a
# container. The publish job only downloads an artifact and calls gh, so it
# keeps the small bound too.
NO_BUILD_JOBS = {
    ('ci.yml', 'plan'),
    ('ci.yml', 'bridge-images'),
    ('isolated-package-build.yml', 'pins'),
    ('release.yml', 'publish'),
}


def test_image_jobs_carry_a_thirty_minute_floor():
    thin = [
        f'{path.name}.{name}={value}'
        for path in WORKFLOWS
        for name, job in jobs_of(path).items()
        if (path.name, name) not in NO_BUILD_JOBS and 'timeout-minutes' in job
        for value in job_timeouts(path.name, name, job)
        if value < 30
    ]
    assert not thin, 'image jobs below the 30 minute floor: ' + ', '.join(thin)


def test_jobs_that_build_nothing_stay_at_five():
    for file_name, job_name in NO_BUILD_JOBS:
        job = jobs_of(next(p for p in WORKFLOWS if p.name == file_name))[job_name]
        assert job.get('timeout-minutes') == 5, f'{file_name}.{job_name} should stay at 5'


def fuzz_targets():
    script = (ROOT / 'scripts' / 'fuzz.sh').read_text(encoding='utf-8')
    match = re.search(r'read -ra targets <<<"\$\{TARGET:-([^}]*)\}"', script)
    assert match, 'fuzz.sh no longer lists its default targets'
    return match.group(1).split()


def fuzz_timed_runs():
    """Every libFuzzer invocation the long job pays R2S_FUZZ_SECONDS for:
    the default targets plus the codec rerun past R2S_MAX_NEST=4, which
    costs a full window of its own."""
    script = (ROOT / 'scripts' / 'fuzz.sh').read_text(encoding='utf-8')
    assert 'codec_nest4' in script, 'fuzz.sh no longer reruns codec past nest 4'
    return len(fuzz_targets()) + 1


def test_fuzz_long_outlasts_its_targets_plus_the_image_floor():
    job = jobs_of(ROOT / '.github' / 'workflows' / 'nightly-jobs.yml')['fuzz-long']
    seconds = [
        int(step['env']['R2S_FUZZ_SECONDS'])
        for step in job['steps']
        if 'R2S_FUZZ_SECONDS' in step.get('env', {})
    ]
    assert len(seconds) >= 1
    # The seeds-only coverage step carries R2S_FUZZ_SECONDS: 0; the timeout
    # covers the longest timed run. The ceiling keeps 30 minutes of margin
    # past the budget, the way the mutation legs do: pure fuzzing alone is
    # the run count times the per-target window.
    need = fuzz_timed_runs() * max(seconds) // 60 + 30
    assert job['timeout-minutes'] >= need + 30, (
        f'fuzz-long needs {need + 30} minutes, has {job["timeout-minutes"]}'
    )


def soak_backends():
    script = (ROOT / 'tests' / 'e2e' / 'run-soak.sh').read_text(encoding='utf-8')
    match = re.search(r'backends=\$\{R2S_SOAK_BACKENDS:-([^}]*)\}', script)
    assert match, 'run-soak.sh no longer lists its default backends'
    return match.group(1).split()


def test_soak_outlasts_its_backends_plus_the_image_floor():
    job = jobs_of(ROOT / '.github' / 'workflows' / 'nightly-jobs.yml')['soak']
    seconds = [
        int(step['env']['R2S_SOAK_SECONDS'])
        for step in job['steps']
        if 'R2S_SOAK_SECONDS' in step.get('env', {})
    ]
    assert len(seconds) == 1
    need = len(soak_backends()) * seconds[0] // 60 + 30
    assert job['timeout-minutes'] >= need, (
        f'soak needs {need} minutes, has {job["timeout-minutes"]}'
    )


def test_the_release_isolation_job_matches_the_ci_one():
    """The tag runs the same pairs on the same runner, so a limit or a step
    changed in one workflow alone leaves the other with a stale copy."""
    ci, release = (
        jobs_of(ROOT / '.github' / 'workflows' / name)['e2e-isolation']
        for name in ('ci.yml', 'release.yml')
    )
    for key in ('runs-on', 'timeout-minutes', 'steps'):
        assert release[key] == ci[key], f'e2e-isolation differs in {key}'


def test_isolation_outlasts_its_sections_with_headroom():
    job = jobs_of(ROOT / '.github' / 'workflows' / 'ci.yml')['e2e-isolation']
    # Two full e2e sections side by side measured about 28 minutes
    # including setup (#577), so the bound keeps roughly double headroom.
    assert job['timeout-minutes'] >= 60, (
        f'isolation needs 60 minutes, has {job["timeout-minutes"]}'
    )

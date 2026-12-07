# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release workflow: a maintainer's tag builds the artifacts into a GitHub release.

A plain version tag becomes a full release marked Latest, while a tag with a
SemVer pre-release suffix (as in v0.2.0-rc.1) becomes a pre-release. The
release attaches the Arduino library zip and the Python sdist and wheel and
publishes nowhere else. Only publishing needs write access, and only for a
version tag: the build job stays read-only so dry runs on pull requests and
dispatches build and upload without a write scope, and the publish job only
downloads the built artifact. This test pins that contract: the tag trigger,
the dry-run path without publishing, the GITHUB_TOKEN scoped to the publish
job, and no personal token or PyPI step.
"""

import subprocess
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'release.yml'
FLAGS_SCRIPT = ROOT / 'scripts' / 'release-flags.sh'


def release_flag(tag):
    out = subprocess.run(
        ['bash', str(FLAGS_SCRIPT), tag], capture_output=True, text=True, check=True
    )
    return out.stdout.strip()


def workflow():
    assert WORKFLOW.is_file(), 'release.yml is missing'
    return yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))


def steps_of(doc):
    (job,) = [job for name, job in doc['jobs'].items() if name == 'release']
    return job


def test_the_workflow_runs_on_a_version_tag_and_dry_runs_without_publishing():
    doc = workflow()
    on = doc.get(True, doc.get('on'))
    assert on['push']['tags'] == ['v*']
    assert on['workflow_dispatch']['inputs']['dry_run']['default'] is True
    assert '.github/workflows/release.yml' in on['pull_request']['paths']


def test_only_the_release_job_can_write():
    doc = workflow()
    top = doc.get('permissions', {})
    assert top.get('contents') != 'write', top
    writers = [
        name
        for name, job in doc['jobs'].items()
        if job.get('permissions', {}).get('contents') == 'write'
    ]
    assert writers == ['release'], writers


def contents_of(doc, job):
    """The contents scope one job runs with, falling back to the top."""
    return (job.get('permissions') or {}).get(
        'contents', (doc.get('permissions') or {}).get('contents')
    )


def test_every_job_a_pull_request_runs_is_read_only():
    """Only publishing needs write, and only for a version tag: every job
    a pull request or a dispatch can reach runs with contents read."""
    doc = workflow()
    assert (doc.get('permissions') or {}).get('contents') == 'read'
    running = {
        name: job
        for name, job in doc['jobs'].items()
        if 'refs/tags/' not in str(job.get('if', ''))
    }
    assert running, 'no job runs on a pull request: the dry run builds nothing'
    bad = sorted(name for name, job in running.items() if contents_of(doc, job) != 'read')
    assert not bad, 'a pull request reaches past read: ' + ', '.join(bad)


def test_the_publish_job_runs_only_for_a_version_tag_after_the_build():
    """The publish job adds nothing: it waits for the read-only build and
    runs for a version tag alone, never for a dry run."""
    doc = workflow()
    assert 'publish' in doc['jobs'], 'release.yml has no publish job'
    assert 'build' in doc['jobs'], 'release.yml has no build job'
    job = doc['jobs']['publish']
    needs = job.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert 'build' in needs, 'the publish job does not wait for the build'
    condition = str(job.get('if', ''))
    assert 'refs/tags/v' in condition, 'the publish job is not bound to a version tag'
    assert 'needs.build.result' in condition and "'success'" in condition, (
        'a red build still publishes: ' + condition
    )
    assert 'dry_run' in condition, 'a dry run still reaches the write scope: ' + condition


def test_the_publish_job_downloads_the_built_artifact_and_runs_no_repository_script():
    """The publish job carries no build tooling: branch code it never runs
    cannot reach the write scope through a repository script."""
    doc = workflow()
    assert 'publish' in doc['jobs'], 'release.yml has no publish job'
    job = doc['jobs']['publish']
    uses = ' '.join(str(step.get('uses', '')) for step in job.get('steps', []))
    assert 'download-artifact' in uses, 'the publish job rebuilds instead of downloading'
    runs = '\n'.join(str(step.get('run', '')) for step in job.get('steps', []))
    assert 'gh release create' in runs, 'the publish job creates no release'
    assert '--prerelease' in runs and '--latest' in runs, 'one tag shape loses its flag'
    bad = [marker for marker in ('scripts/', 'tools/', 'make ', 'task ') if marker in runs]
    assert not bad, 'the publish job runs a repository script: ' + ', '.join(bad)


def test_every_checkout_disables_credential_persistence():
    """A checkout that keeps its credentials hands the token to every later
    step, so each one in this workflow drops them."""
    doc = workflow()
    checkouts = [
        (name, step)
        for name, job in doc['jobs'].items()
        for step in job.get('steps', [])
        if 'checkout' in str(step.get('uses', ''))
    ]
    assert checkouts, 'release.yml checks out nothing'
    bad = sorted(
        name
        for name, step in checkouts
        if (step.get('with') or {}).get('persist-credentials') is not False
    )
    assert not bad, 'checkouts keeping credentials: ' + ', '.join(bad)


def test_a_pull_request_dry_run_still_builds_and_uploads_the_artifacts():
    """The dry run stays useful without a write scope: the build job runs
    outside tags, builds the shared script and uploads what it built."""
    doc = workflow()
    assert 'build' in doc['jobs'], 'release.yml has no build job'
    job = doc['jobs']['build']
    assert 'refs/tags/' not in str(job.get('if', '')), 'the build skips the dry run'
    runs = '\n'.join(str(step.get('run', '')) for step in job.get('steps', []))
    assert 'scripts/build-release-artifacts.sh' in runs, 'the build skips the shared script'
    uses = ' '.join(str(step.get('uses', '')) for step in job.get('steps', []))
    assert 'upload-artifact' in uses, 'the dry run builds but uploads nothing'


def test_the_release_uses_the_built_in_token_and_publishes_nowhere_else():
    text = WORKFLOW.read_text(encoding='utf-8')
    assert 'secrets.' not in text
    assert 'github.token' in text
    runs = '\n'.join(str(step.get('run', '')) for step in steps_of(workflow())['steps'])
    lowered = runs.lower()
    assert 'pypi' not in lowered
    assert 'twine' not in lowered


def test_the_tag_builds_the_shared_artifact_script_and_reads_the_changelog():
    job = steps_of(workflow())
    runs = '\n'.join(str(step.get('run', '')) for step in job['steps'])
    assert 'scripts/build-release-artifacts.sh' in runs
    assert 'CHANGELOG.md' in runs


def test_a_plain_tag_publishes_as_a_full_release_marked_latest():
    assert release_flag('v0.2.0') == '--latest'


def test_a_suffixed_tag_publishes_as_a_pre_release():
    assert release_flag('v0.2.0-rc.1') == '--prerelease'


def test_only_a_release_tag_without_dry_run_creates_the_release():
    job = steps_of(workflow())
    publishers = [step for step in job['steps'] if 'gh release create' in str(step.get('run', ''))]
    assert len(publishers) == 1
    run = str(publishers[0]['run'])
    assert 'release-flags.sh' in run, run
    assert '--prerelease' not in run and '--latest' not in run, run
    guard = str(publishers[0].get('if', ''))
    assert 'refs/tags/v' in guard and 'dry_run' in guard, guard


def test_release_calls_the_nightly_jobs_on_a_tag_only():
    doc = workflow()
    callers = [
        name for name, job in doc['jobs'].items() if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert len(callers) == 1
    assert 'refs/tags/v' in str(doc['jobs'][callers[0]].get('if', ''))


def test_release_skips_the_time_boxed_fuzzing():
    """Fuzzing for a fixed time can disagree between two runs of one commit;
    the seed corpus replay in CI is the deterministic part."""
    doc = workflow()
    (caller,) = [
        job for job in doc['jobs'].values() if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert (caller.get('with') or {}).get('fuzz') is False


def test_release_skips_the_time_boxed_soak():
    """The two hour soak runs on the nightly schedule only."""
    doc = workflow()
    (caller,) = [
        job for job in doc['jobs'].values() if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert (caller.get('with') or {}).get('soak') is False


def test_release_publishes_only_after_the_nightly_jobs():
    doc = workflow()
    callers = [
        name for name, job in doc['jobs'].items() if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    (job,) = [job for name, job in doc['jobs'].items() if name == 'release']
    needs = job.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert callers[0] in needs


def test_the_release_runs_the_isolation_pairs_in_full_on_a_tag():
    """Pull requests run isolation only when selected, so the tag runs the
    whole pairs here before anything is published."""
    doc = workflow()
    assert 'e2e-isolation' in doc['jobs'], 'release.yml runs no isolation pairs'
    job = doc['jobs']['e2e-isolation']
    assert 'refs/tags/v' in str(job.get('if', '')), 'the pairs gate on the tag'
    assert job.get('timeout-minutes', 0) >= 60, 'the pairs need their hour'
    runs = '\n'.join(str(step.get('run', '')) for step in job['steps'])
    assert 'make test NIGHTLY=1' in runs
    assert 'R2S_E2E_SKIP' in '\n'.join(str(step.get('env', '')) for step in job['steps'])


def test_the_release_publishes_only_after_the_isolation_pairs():
    doc = workflow()
    (job,) = [job for name, job in doc['jobs'].items() if name == 'release']
    needs = job.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert 'e2e-isolation' in needs
    condition = str(job.get('if', ''))
    assert 'needs.e2e-isolation.result' in condition
    assert "'success'" in condition and "'skipped'" in condition


def test_release_still_builds_when_the_nightly_call_is_skipped():
    """A skipped caller must not skip the build: pull requests touching this
    file and manual dispatches run the same build without publishing."""
    doc = workflow()
    (job,) = [job for name, job in doc['jobs'].items() if name == 'release']
    condition = str(job.get('if', ''))
    assert 'always()' in condition, 'a skipped nightly call skips the release build'
    assert 'needs.nightly.result' in condition
    assert "'success'" in condition and "'skipped'" in condition
    assert "'failure'" not in condition and "'cancelled'" not in condition


def test_a_tag_the_repository_version_does_not_name_refuses_to_publish():
    job = steps_of(workflow())
    gates = [step for step in job['steps'] if 'GITHUB_REF_NAME' in str(step.get('run', ''))]
    assert gates, 'no step refuses a tag VERSION does not name'
    assert any('refs/tags/v' in str(step.get('if', '')) for step in gates)
    runs = '\n'.join(str(step.get('run', '')) for step in gates)
    assert 'VERSION' in runs

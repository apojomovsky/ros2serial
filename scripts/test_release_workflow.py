# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release workflow: a maintainer's tag builds the artifacts into a GitHub release.

Only plain version tags publish, each as a full release marked Latest: the
artifact build and set_version take major.minor.patch only, so a suffixed
tag is refused before anything publishes. The release attaches the Arduino
library zip and the Python sdist and wheel and publishes nowhere else. Only
publishing needs write access, and only for a version tag: the build job
stays read-only so dry runs on pull requests and dispatches build and upload
without a write scope, and the publish job only downloads the built
artifact. This test pins that contract: the tag trigger, the dry-run path
without publishing, the per-run App installation token readable only by the
publish job through the release environment, and no personal token or PyPI
step.
"""

import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'release.yml'


def workflow():
    assert WORKFLOW.is_file(), 'release.yml is missing'
    return yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))


def build_of(doc):
    (job,) = [job for name, job in doc['jobs'].items() if name == 'build']
    return job


def publish_of(doc):
    (job,) = [job for name, job in doc['jobs'].items() if name == 'publish']
    return job


def create_run(doc):
    """The shell of the publish step that creates the release."""
    (step,) = [
        step
        for step in publish_of(doc)['steps']
        if 'gh release create' in str(step.get('run', ''))
    ]
    return str(step['run'])


def release_concurrency_of(doc):
    """The release workflow's own concurrency mapping, whatever shape it takes."""
    concurrency = doc.get('concurrency', '')
    if isinstance(concurrency, dict):
        return concurrency
    return {'group': concurrency}


def cut_group():
    """The cut workflow's own concurrency group, whatever shape it takes."""
    cut = yaml.safe_load(
        (ROOT / '.github' / 'workflows' / 'cut-release.yml').read_text(encoding='utf-8')
    )
    concurrency = cut.get('concurrency', '')
    if isinstance(concurrency, dict):
        return str(concurrency.get('group', ''))
    return str(concurrency)


def test_the_workflow_runs_on_a_version_tag_and_dry_runs_without_publishing():
    doc = workflow()
    on = doc.get(True, doc.get('on'))
    assert on['push']['tags'] == ['v*']
    assert on['workflow_dispatch']['inputs']['dry_run']['default'] is True
    assert '.github/workflows/release.yml' in on['pull_request']['paths']


def test_only_the_publish_job_can_write():
    doc = workflow()
    top = doc.get('permissions', {})
    assert top.get('contents') != 'write', top
    writers = [
        name
        for name, job in doc['jobs'].items()
        if job.get('permissions', {}).get('contents') == 'write'
    ]
    assert writers == ['publish'], writers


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


def environment_of(job):
    """The environment name a job runs in, whatever shape it takes."""
    environment = job.get('environment', '')
    if isinstance(environment, dict):
        return environment.get('name', '')
    return environment


def test_the_publish_job_runs_in_the_release_environment():
    """Only the publish job may read the release credential, so it alone
    names the approval-gated release environment, and only for a version
    tag: a rehearsal spends no credential, so it enters no environment,
    which the branch policy would otherwise reject before the verdict."""
    doc = workflow()
    environment = environment_of(doc['jobs']['publish'])
    assert "'release'" in environment, 'the publish lost the release environment: ' + environment
    assert 'refs/tags/v' in environment, 'the environment is not bound to a tag: ' + environment
    assert 'rehearsal' in environment, 'a rehearsal deploys into the release environment'
    assert "|| ''" in environment, 'a rehearsal enters an environment: ' + environment
    others = sorted(
        name for name, job in doc['jobs'].items() if name != 'publish' and 'environment' in job
    )
    assert not others, 'another job enters the release environment: ' + ', '.join(others)


APP_SECRETS = ('R2S_RELEASE_APP_ID', 'R2S_RELEASE_APP_PRIVATE_KEY')


def secret_refs(job):
    """The secret names one job references."""
    return sorted(set(re.findall(r'secrets\.([A-Za-z_][A-Za-z0-9_]*)', str(job))))


def test_only_the_publish_job_references_the_environment_secrets():
    """The App ID and private key live as release environment secrets, so
    only the publish job running in that environment may reference them."""
    doc = workflow()
    users = sorted(name for name, job in doc['jobs'].items() if 'secrets.' in str(job))
    assert users == ['publish'], 'the credential reaches past publish: ' + ', '.join(users)
    assert secret_refs(doc['jobs']['publish']) == sorted(APP_SECRETS)


def test_no_other_workflow_reads_the_release_environment_or_its_secrets():
    """The environment gates its secrets per workflow file, so no job in any
    other workflow may name the release environment or the App secrets."""
    others = sorted(
        f'{path.name}.{name}'
        for path in sorted((ROOT / '.github' / 'workflows').glob('*.yml'))
        if path.name != 'release.yml'
        for name, job in (
            yaml.safe_load(path.read_text(encoding='utf-8')).get('jobs') or {}
        ).items()
        if environment_of(job) == 'release'
        or any(secret in secret_refs(job) for secret in APP_SECRETS)
    )
    assert not others, 'the credential reaches past release.yml publish: ' + ', '.join(others)


def test_the_publish_job_mints_a_per_run_installation_token():
    """The credential is an App installation token minted per run for this
    repository, and the release creation spends that token. The mint step
    passes the App credential and only the contents scope the release
    needs: an unspecified token would carry every permission the App
    holds, so the step names exactly one."""
    doc = workflow()
    job = publish_of(doc)
    minted = [
        step
        for step in job['steps']
        if str(step.get('uses', '')).startswith('actions/create-github-app-token@')
    ]
    assert len(minted) == 1, 'the publish job mints no installation token'
    token_id = minted[0].get('id')
    assert token_id, 'the mint step carries no id for the release step to spend'
    assert set(minted[0].get('with') or {}) == {
        'app-id',
        'private-key',
        'permission-contents',
    }, minted[0].get('with')
    assert (minted[0].get('with') or {}).get('permission-contents') == 'write', minted[0].get(
        'with'
    )
    (create,) = [step for step in job['steps'] if 'gh release create' in str(step.get('run', ''))]
    assert (create.get('env') or {}).get(
        'GH_TOKEN'
    ) == '${{ steps.' + token_id + '.outputs.token }}'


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


def test_the_publish_job_survives_a_skipped_gate():
    """The publish survives a skipped gate upstream: an `if` without a
    status function carries an implicit success check over the whole needs
    chain, so the nightly caller concluding skipped (every leg off on a
    tag) would skip the publish even with a green build. The publish carries
    `always()` and names the results it accepts, the way the build does."""
    doc = workflow()
    job = publish_of(doc)
    needs = job.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert 'build' in needs, 'the publish job does not wait for the build'
    _, caller = isolated_caller_of(doc)
    assert caller, 'release.yml calls the isolated package build once'
    assert 'isolated' in needs, 'the publish job does not wait for the isolated build'
    condition = str(job.get('if', ''))
    assert 'always()' in condition, 'a skipped gate upstream skips the publish: ' + condition
    assert "needs.build.result == 'success'" in condition, (
        'a red build still publishes: ' + condition
    )
    assert "needs.isolated.result == 'success'" in condition, (
        'an isolated failure still publishes: ' + condition
    )
    assert "'skipped'" not in condition, 'a skipped build still publishes: ' + condition
    assert 'refs/tags/v' in condition, 'the publish job is not bound to a version tag'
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
    assert '--latest' in runs, 'the release loses its Latest marking'
    assert '--prerelease' not in runs, 'a tag shape still ships a pre-release'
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


def test_the_release_spends_a_per_run_token_and_publishes_nowhere_else():
    """The publish step spends the token the same run minted, never a
    long-lived personal token, and the release goes to GitHub alone."""
    text = WORKFLOW.read_text(encoding='utf-8')
    assert 'R2S_RELEASE_TOKEN' not in text
    assert 'github.token' not in text
    runs = '\n'.join(
        str(step.get('run', ''))
        for job in (build_of(workflow()), publish_of(workflow()))
        for step in job['steps']
    )
    lowered = runs.lower()
    assert 'pypi' not in lowered
    assert 'twine' not in lowered


def test_the_tag_builds_the_shared_artifact_script_and_reads_the_changelog():
    job = build_of(workflow())
    runs = '\n'.join(str(step.get('run', '')) for step in job['steps'])
    assert 'scripts/build-release-artifacts.sh' in runs
    assert 'CHANGELOG.md' in runs


def test_only_a_release_tag_without_dry_run_creates_the_release():
    doc = workflow()
    job = publish_of(doc)
    publishers = [step for step in job['steps'] if 'gh release create' in str(step.get('run', ''))]
    assert len(publishers) == 1
    run = str(publishers[0]['run'])
    assert 'release-flags.sh' not in run, run
    assert '--latest' in run, run
    assert '--prerelease' not in run, run
    guard = str(job.get('if', ''))
    assert 'refs/tags/v' in guard and 'dry_run' in guard, guard


def test_the_publish_uses_the_typed_dry_run_input():
    """A manual dispatch with dry_run=false must publish: the dispatch
    sends the input as text, so comparing the event payload with a
    boolean never matches. The typed inputs context carries the real
    boolean, the way the cut workflow already reads it."""
    condition = str(publish_of(workflow()).get('if', ''))
    assert 'event.inputs.dry_run' not in condition, (
        'the publish compares a string input with a boolean: ' + condition
    )
    assert 'inputs.dry_run' in condition, 'the publish lost its dry-run guard: ' + condition


def test_every_tag_publishes_as_a_full_release_marked_latest():
    """Plain versions only: the artifact build and set_version refuse a
    suffix, so the publish carries one fixed flag and no per-tag case."""
    run = create_run(workflow())
    assert '--latest' in run, run
    assert '--prerelease' not in run, run
    assert 'case ' not in run, 'the publish still selects a flag per tag: ' + run


def test_the_release_has_no_pre_release_path():
    """The workflow agrees with the build script and set_version: no
    step, guard or comment still names a pre-release."""
    text = WORKFLOW.read_text(encoding='utf-8')
    assert '--prerelease' not in text, 'a tag shape still ships a pre-release'
    assert 'pre-release suffix' not in text, 'the header still promises a pre-release'


def test_pull_request_runs_never_share_a_lane_with_a_tag_publish():
    """A pull request touching this workflow must not queue behind or
    cancel a pending tag publish: the group names the ref, so each ref
    runs in its own lane."""
    group = str(release_concurrency_of(workflow()).get('group', ''))
    assert 'github.ref' in group, 'one shared group still serializes every run: ' + group


def test_only_pull_request_runs_cancel_each_other():
    """A stale pull request never waits behind its own older run, while
    a tag publish or a dispatch is never cancelled."""
    cancel = release_concurrency_of(workflow()).get('cancel-in-progress', '')
    assert cancel == "${{ github.event_name == 'pull_request' }}", cancel


def test_neither_a_tag_publish_nor_a_pull_request_shares_the_cut_lane():
    """The cut keeps its own lane while release runs lane per ref, so no
    tag publish, pull request or dispatch ever queues behind a cut."""
    release_group = str(release_concurrency_of(workflow()).get('group', ''))
    assert 'github.ref' in release_group, 'one shared group still meets the cut: ' + release_group
    for ref in ('refs/tags/v0.2.0', 'refs/pull/1/merge', 'refs/heads/master'):
        rendered = release_group.replace('${{ github.ref }}', ref)
        assert rendered != cut_group(), ref + ' shares the cut lane: ' + rendered


def test_the_publish_downloads_what_the_build_uploads():
    """The handoff names one artifact and one layout: a rename on either
    side breaks the tag release, so the names and paths must match."""
    doc = workflow()
    (upload,) = [
        step for step in build_of(doc)['steps'] if 'upload-artifact' in str(step.get('uses', ''))
    ]
    (download,) = [
        step
        for step in publish_of(doc)['steps']
        if 'download-artifact' in str(step.get('uses', ''))
    ]
    assert upload['with']['name'] == download['with']['name'] == 'release-artifacts'
    assert 'dist' in str(upload['with']['path']) and 'notes.md' in str(upload['with']['path'])
    assert download['with']['path'] == '.'
    run = create_run(doc)
    assert '--notes-file notes.md' in run and 'dist/*' in run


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
    build = build_of(doc)
    needs = build.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert callers[0] in needs
    publish = publish_of(doc)
    publish_needs = publish.get('needs', [])
    if isinstance(publish_needs, str):
        publish_needs = [publish_needs]
    assert 'build' in publish_needs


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
    build = build_of(doc)
    needs = build.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert 'e2e-isolation' in needs
    condition = str(build.get('if', ''))
    assert 'needs.e2e-isolation.result' in condition
    assert "'success'" in condition and "'skipped'" in condition
    publish = publish_of(doc)
    publish_needs = publish.get('needs', [])
    if isinstance(publish_needs, str):
        publish_needs = [publish_needs]
    assert 'build' in publish_needs


def test_release_still_builds_when_the_nightly_call_is_skipped():
    """A skipped caller must not skip the build: pull requests touching this
    file and manual dispatches run the same build without publishing."""
    doc = workflow()
    job = build_of(doc)
    condition = str(job.get('if', ''))
    assert 'always()' in condition, 'a skipped nightly call skips the release build'
    assert 'needs.nightly.result' in condition
    assert "'success'" in condition and "'skipped'" in condition
    assert "'failure'" not in condition and "'cancelled'" not in condition


def test_a_tag_the_repository_version_does_not_name_refuses_to_publish():
    job = build_of(workflow())
    gates = [step for step in job['steps'] if 'GITHUB_REF_NAME' in str(step.get('run', ''))]
    assert gates, 'no step refuses a tag VERSION does not name'
    assert any('refs/tags/v' in str(step.get('if', '')) for step in gates)
    runs = '\n'.join(str(step.get('run', '')) for step in gates)
    assert 'VERSION' in runs


def isolated_caller_of(doc):
    """The one release job calling the reusable isolated package build."""
    callers = [
        name
        for name, job in doc['jobs'].items()
        if 'isolated-package-build.yml' in str(job.get('uses', ''))
    ]
    assert len(callers) == 1, 'release.yml calls the isolated package build once'
    return callers[0], doc['jobs'][callers[0]]


def test_the_isolated_package_build_is_a_reusable_workflow():
    """The tag gate lives in the release caller, so the isolated workflow triggers on nothing."""
    text = (ROOT / '.github' / 'workflows' / 'isolated-package-build.yml').read_text(
        encoding='utf-8'
    )
    doc = yaml.safe_load(text)
    triggers = doc.get(True, doc.get('on'))
    assert set(triggers) == {'workflow_call'}, f'the isolated build is not reusable: {triggers}'


def test_release_calls_the_isolated_package_build_on_a_tag_only():
    doc = workflow()
    _, caller = isolated_caller_of(doc)
    assert 'refs/tags/v' in str(caller.get('if', '')), 'the isolated build gates on the tag'


def test_the_publish_waits_for_the_isolated_build_for_every_distro():
    """The publish job needs the isolated caller, which fans out once per distro."""
    doc = workflow()
    name, _ = isolated_caller_of(doc)
    needs = publish_of(doc).get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert name in needs, 'the publish job does not wait for the isolated build'
    condition = str(publish_of(doc).get('if', ''))
    assert f"needs.{name}.result == 'success'" in condition, (
        'an isolated failure still publishes: ' + condition
    )
    text = (ROOT / '.github' / 'workflows' / 'isolated-package-build.yml').read_text(
        encoding='utf-8'
    )
    called = yaml.safe_load(text)['jobs']
    strategy = str(called['isolated'].get('strategy', ''))
    assert 'needs.pins.outputs.matrix' in strategy, (
        'the isolated build runs once per distro from the pins matrix'
    )


def test_the_release_call_sets_pic_sim_explicitly():
    """Pic-sim needs a private image and an external package grant, so the tag
    keeps it off and the isolated build gates the publish instead."""
    doc = workflow()
    (caller,) = [
        job for job in doc['jobs'].values() if 'nightly-jobs.yml' in str(job.get('uses', ''))
    ]
    assert (caller.get('with') or {}).get('pic_sim') is False, (
        'the release caller leaves pic_sim to its default: pic-sim blocks the publish'
    )


def rehearsal_of(doc):
    """The rehearsal dispatch input."""
    on = doc.get(True, doc.get('on'))
    return on['workflow_dispatch']['inputs']['rehearsal']


def test_the_release_offers_a_rehearsal_dispatch():
    """A rehearsal walks the tag run without publishing: the gates run, the
    build runs, and the publish job starts and stops before the token step,
    without pushing a tag."""
    doc = workflow()
    on = doc.get(True, doc.get('on'))
    assert on['workflow_dispatch']['inputs']['dry_run']['default'] is True
    rehearsal = rehearsal_of(doc)
    assert rehearsal.get('type') == 'boolean'
    assert rehearsal.get('default') is False


def test_the_gates_run_on_a_rehearsal():
    """The gates keep their tag trigger and also run on a rehearsal, so the
    rehearsal walks the same job graph a tag run walks. The dispatch sends
    the input as text, so the gates accept the string spelling too: a
    boolean-only check would skip the rehearsal with no signal."""
    doc = workflow()
    for name in ('nightly', 'e2e-isolation', 'isolated'):
        condition = str(doc['jobs'][name].get('if', ''))
        assert 'refs/tags/v' in condition, name + ' lost its tag gate: ' + condition
        assert 'rehearsal' in condition, name + ' skips the rehearsal: ' + condition
        assert "rehearsal == 'true'" in condition, (
            name + ' misses the text spelling of the input: ' + condition
        )


def test_the_publish_starts_on_a_rehearsal():
    """The publish still needs a green build and isolated build and still
    names the tag, and a rehearsal starts it even with the dry run on."""
    doc = workflow()
    condition = str(publish_of(doc).get('if', ''))
    assert 'refs/tags/v' in condition, 'the publish lost its tag gate: ' + condition
    assert 'rehearsal' in condition, 'a rehearsal skips the publish: ' + condition
    assert "needs.build.result == 'success'" in condition
    assert "needs.isolated.result == 'success'" in condition
    assert 'dry_run' in condition, 'a rehearsal needs the dry run off: ' + condition
    assert "rehearsal == 'true'" in condition, (
        'the publish misses the text spelling of the input: ' + condition
    )


def test_the_tag_guard_runs_on_a_tag_only():
    """The tag identity guard names the release commit, which a rehearsal
    has no tag to check, so it runs on a tag and stays skipped otherwise."""
    doc = workflow()
    (guard,) = [
        step
        for step in publish_of(doc)['steps']
        if step.get('name') == 'Refuse a tag off the release commit'
    ]
    assert 'refs/tags/v' in str(guard.get('if', '')), 'the tag guard runs off a tag'


def test_a_rehearsal_stops_before_the_token_step():
    """The mint, download and create steps stay skipped on a rehearsal, and
    a rehearsal-only step confirms the guard held without reading a secret
    or running a repository script."""
    doc = workflow()
    job = publish_of(doc)
    (mint,) = [
        step
        for step in job['steps']
        if str(step.get('uses', '')).startswith('actions/create-github-app-token@')
    ]
    assert 'rehearsal' in str(mint.get('if', '')), 'a rehearsal mints the App token'
    assert "rehearsal != 'true'" in str(mint.get('if', '')), (
        'the mint step misses the text spelling of the input: ' + str(mint.get('if', ''))
    )
    (download,) = [
        step for step in job['steps'] if 'download-artifact' in str(step.get('uses', ''))
    ]
    assert 'rehearsal' in str(download.get('if', '')), 'a rehearsal downloads the artifacts'
    (create,) = [step for step in job['steps'] if 'gh release create' in str(step.get('run', ''))]
    assert 'rehearsal' in str(create.get('if', '')), 'a rehearsal creates the release'
    assert "rehearsal != 'true'" in str(create.get('if', '')), (
        'the create step misses the text spelling of the input: ' + str(create.get('if', ''))
    )
    (verdict,) = [
        step for step in job['steps'] if 'rehearsal' in str(step.get('name', '')).lower()
    ]
    assert 'rehearsal' in str(verdict.get('if', '')), 'the verdict runs past the rehearsal'
    assert "rehearsal == 'true'" in str(verdict.get('if', '')), (
        'the verdict misses the text spelling of the input: ' + str(verdict.get('if', ''))
    )
    assert 'secrets.' not in str(verdict), 'the verdict reads a secret'
    run = str(verdict.get('run', ''))
    assert 'rehearsal' in run, 'the verdict never says it rehearsed'
    bad = [marker for marker in ('scripts/', 'tools/', 'make ', 'task ') if marker in run]
    assert not bad, 'the verdict runs a repository script: ' + ', '.join(bad)


def publish_steps_before_create(doc):
    """The publish steps that run ahead of the step creating the release."""
    steps = publish_of(doc)['steps']
    (index,) = [
        i for i, step in enumerate(steps) if 'gh release create' in str(step.get('run', ''))
    ]
    return steps[:index]


def test_the_publish_attaches_checksums_of_every_asset():
    """A user checks a download against SHA256SUMS, which the publish
    writes over every downloaded asset and attaches beside them."""
    runs = '\n'.join(str(step.get('run', '')) for step in publish_steps_before_create(workflow()))
    assert 'sha256sum' in runs and 'SHA256SUMS' in runs, 'the publish writes no checksums'
    assert 'dist/*' in create_run(workflow()), 'the release attaches less than dist/'


def test_the_publish_attests_every_asset_before_the_release():
    """Each asset carries build provenance a user verifies with
    gh attestation verify, minted from the run's OIDC identity."""
    doc = workflow()
    job = publish_of(doc)
    (step,) = [
        step
        for step in publish_steps_before_create(doc)
        if str(step.get('uses', '')).startswith('actions/attest-build-provenance@')
    ]
    assert re.fullmatch(r'actions/attest-build-provenance@[0-9a-f]{40}', step['uses'].split()[0])
    assert (step.get('with') or {}).get('subject-path') == 'dist/*'
    before = publish_steps_before_create(doc)
    (sums,) = [i for i, each in enumerate(before) if 'SHA256SUMS' in str(each.get('run', ''))]
    assert sums < before.index(step), 'the attestation misses SHA256SUMS'
    assert 'rehearsal' in str(step.get('if', '')), 'a rehearsal would attest nothing'
    assert job['permissions'].get('id-token') == 'write'
    assert job['permissions'].get('attestations') == 'write'


def test_only_the_publish_job_can_mint_an_attestation():
    """The OIDC and attestation scopes stay with the job that publishes."""
    doc = workflow()
    holders = sorted(
        name
        for name, job in doc['jobs'].items()
        if (job.get('permissions') or {}).get('id-token') == 'write'
        or (job.get('permissions') or {}).get('attestations') == 'write'
    )
    assert holders == ['publish'], holders

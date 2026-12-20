# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The weekly release rehearsal: the whole release path on a schedule.

Every Monday the release-rehearsal workflow rehearses the runbook
(dispatching the release rehearsal on master, the isolated build on every
pinned distro, and the cut dry run) and files a single issue when any of it
rots. A scheduled run never tags, never publishes and never opens a release
pull request: it only dispatches rehearsals and dry runs. This pins that
contract from the workflow file, the reporter script and the release page.
"""

import json
import os
import re
import stat
import subprocess
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'release-rehearsal.yml'
SCRIPT = ROOT / 'scripts' / 'report-release-rehearsal.sh'
RUNBOOK = ROOT / 'docs' / 'releasing.md'

ISSUE_TITLE = 'Release rehearsal failed'


def workflow():
    assert WORKFLOW.is_file(), 'release-rehearsal.yml is missing'
    return yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))


def triggers(doc):
    return doc.get(True, doc.get('on'))


def runs_of(job):
    return '\n'.join(str(step.get('run', '')) for step in job.get('steps', []))


def test_the_workflow_runs_weekly_and_on_dispatch_only():
    """The rehearsal is a schedule, not a PR gate: weekly plus manual."""
    on = triggers(workflow())
    assert set(on) == {'schedule', 'workflow_dispatch'}, on
    (entry,) = on['schedule']
    fields = entry['cron'].split()
    assert len(fields) == 5, entry['cron']
    assert fields[2] == '*' and fields[4] != '*', entry['cron']


def test_the_workflow_dispatches_the_release_rehearsal_on_master():
    """The rehearsal leg walks the exact runbook path: release.yml with
    rehearsal=true on master, watched to completion."""
    job = workflow()['jobs']['rehearsal']
    runs = runs_of(job)
    assert 'gh workflow run release.yml --ref master -F rehearsal=true' in runs
    assert 'rehearsal=false' not in runs
    assert '--ref master' in runs
    watch = [step for step in job['steps'] if 'gh run watch' in str(step.get('run', ''))]
    assert len(watch) == 1
    assert '--exit-status' in str(watch[0]['run'])
    assert job.get('timeout-minutes', 0) >= 180


def test_the_workflow_runs_the_isolated_build_on_every_distro():
    """The isolated leg calls the reusable build with no distro filter, so
    every pinned distro builds, and no selection skips its steps."""
    callers = [
        job
        for job in workflow()['jobs'].values()
        if 'isolated-package-build.yml' in str(job.get('uses', ''))
    ]
    assert len(callers) == 1, 'release-rehearsal.yml runs the isolated build no or twice'
    assert 'only_distro' not in (callers[0].get('with') or {})
    assert 'selected' not in (callers[0].get('with') or {})


def test_the_workflow_runs_the_cut_dry_run_on_master():
    """The cut leg walks the runbook dry run: cut-release.yml with
    dry_run=true on master, watched to completion."""
    job = workflow()['jobs']['cut-dry-run']
    runs = runs_of(job)
    assert 'gh workflow run cut-release.yml --ref master' in runs
    assert 'dry_run=true' in runs
    assert 'dry_run=false' not in runs
    assert 'bump=auto' in runs
    watch = [step for step in job['steps'] if 'gh run watch' in str(step.get('run', ''))]
    assert len(watch) == 1
    assert '--exit-status' in str(watch[0]['run'])


def test_a_scheduled_run_cannot_tag_publish_or_open_a_release_pr():
    """The rehearsal proves the path without spending it: no tag, no
    release, no attestation, no App credential and no pull request."""
    text = WORKFLOW.read_text(encoding='utf-8')
    for marker in (
        'gh release create',
        'git tag ',
        'attest-build-provenance',
        'create-github-app-token',
        'R2S_RELEASE_APP',
        'R2S_RELEASE_TOKEN',
        'gh pr create',
    ):
        assert marker not in text, f'a scheduled rehearsal reaches past dry runs: {marker}'
    assert "'release'" not in text, 'a rehearsal deploys into the release environment'


def test_every_job_stays_read_only_but_the_reporter():
    """Dispatching needs actions:write on the two dispatch legs; only the
    reporter may write issues, and no job writes contents."""
    doc = workflow()
    assert (doc.get('permissions') or {}).get('contents') == 'read'
    for name, job in doc['jobs'].items():
        contents = (job.get('permissions') or {}).get(
            'contents', (doc.get('permissions') or {}).get('contents')
        )
        assert contents == 'read', f'{name} runs past read'
    writers = sorted(
        name
        for name, job in doc['jobs'].items()
        if (job.get('permissions') or {}).get('issues') == 'write'
    )
    assert writers == ['report'], writers
    dispatchers = sorted(
        name
        for name, job in doc['jobs'].items()
        if (job.get('permissions') or {}).get('actions') == 'write'
    )
    assert dispatchers == ['cut-dry-run', 'rehearsal'], dispatchers


def test_every_checkout_drops_its_credentials():
    """A checkout that keeps its token hands it to every later step."""
    checkouts = [
        (name, step)
        for name, job in workflow()['jobs'].items()
        for step in job.get('steps', [])
        if 'checkout' in str(step.get('uses', ''))
    ]
    assert checkouts, 'the reporter checks out nothing to run the script'
    bad = sorted(
        name
        for name, step in checkouts
        if (step.get('with') or {}).get('persist-credentials') is not False
    )
    assert not bad, 'checkouts keeping credentials: ' + ', '.join(bad)


def reporter():
    doc = workflow()
    assert 'report' in doc['jobs'], 'release-rehearsal.yml has no report job'
    return doc, doc['jobs']['report']


def test_the_reporter_waits_for_every_leg_and_runs_on_the_schedule():
    """The reporter still runs when a leg fails, so a red week always
    files, and a green week always closes: always() lifts the implicit
    success check, and the schedule gate keeps manual runs quiet."""
    doc, job = reporter()
    needs = job.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert {'rehearsal', 'isolated', 'cut-dry-run'} <= set(needs), needs
    condition = str(job.get('if', ''))
    assert 'always()' in condition, condition
    assert "github.event_name == 'schedule'" in condition, condition
    assert job.get('permissions', {}).get('issues') == 'write'


def test_the_reporter_files_on_red_and_closes_on_green():
    """The file step runs on failure, the close step on success, and both
    run the reporter script with the run id beside the repository."""
    _, job = reporter()
    steps = job['steps']
    filed = [step for step in steps if 'report-release-rehearsal.sh' in str(step.get('run', ''))]
    assert len(filed) == 2, filed
    assert any('failure()' in str(step.get('if', '')) for step in filed)
    assert any('success()' in str(step.get('if', '')) for step in filed)
    assert any('--close' in str(step.get('run', '')) for step in filed)
    runs = runs_of(job)
    assert 'GITHUB_RUN_ID' in runs
    envs = [step.get('env', {}) or {} for step in steps]
    assert any(str(env.get('GH_REPO')) == '${{ github.repository }}' for env in envs)


def script_text():
    assert SCRIPT.is_file(), 'report-release-rehearsal.sh is missing'
    return SCRIPT.read_text(encoding='utf-8')


def test_the_reporter_keeps_one_issue_with_the_release_labels():
    """One fixed title per week, labelled bug and priority:high: a red
    week opens it or comments on the open one, never a second thread."""
    text = script_text()
    assert ISSUE_TITLE in text
    assert '.title == $title' in text
    assert 'gh issue create' in text
    assert 'gh issue comment' in text
    assert '--label bug' in text
    assert '--label priority:high' in text


def test_the_reporter_names_each_failed_job_and_links_its_run():
    """The body says which leg rotted and where to read it: the failed
    weekly job with its page, beside the dispatched run it watched."""
    text = script_text()
    assert 'gh run view' in text
    assert 'actions/runs' in text
    assert 'conclusion' in text


def test_the_report_close_step_runs_the_script_with_the_close_flag():
    """The next green run closes the thread with the green run linked, so
    the issue tracks the current state instead of lingering."""
    text = script_text()
    assert '--close' in text
    assert 'gh issue close' in text
    assert '--comment' in text


def test_the_runbook_names_the_weekly_rehearsal_and_gates_the_release():
    """A release starts only when the last scheduled rehearsal is green."""
    text = RUNBOOK.read_text(encoding='utf-8')
    assert 'release-rehearsal.yml' in text
    assert re.search(
        r'starts only when the last scheduled\s+run of `release-rehearsal\.yml` is green',
        text,
    ), 'the release floats free of the rehearsal'


STUB = """\
#!/usr/bin/env bash
set -uo pipefail
log="${GH_STUB_LOG:?}"
printf 'gh %s\\n' "$*" >>"$log"
if [ "$1 $2" = "run view" ] && [ "$3" != "--job" ]; then
  # The real --jq projection prints one "<id> <name> <conclusion>" row per
  # failed or cancelled job: emulate that result directly.
  printf '%s\\n' "$GH_STUB_FAILED_JOBS"
elif [ "$1 $2" = "run view" ]; then
  printf '%s\\n' "$GH_STUB_JOB_LOG"
elif [ "$1 $2" = "issue list" ]; then
  # The real --jq filter prints the number of the open issue matching the
  # fixed title, or nothing: emulate that result directly.
  printf '%s\\n' "$GH_STUB_OPEN_ISSUE"
else
  for arg in "$@"; do
    case "$arg" in
      --body-file) cat_next=1 ;;
      *) if [ "${cat_next:-0}" = 1 ]; then cat "$arg" >>"$log"; cat_next=0; fi ;;
    esac
  done
fi
"""


def run_script(tmp, *args, run_json, failed_jobs='', job_log='', open_issue=''):
    """Run the reporter against a stubbed gh and return the stub log."""
    bindir = tmp / 'bin'
    bindir.mkdir()
    gh = bindir / 'gh'
    gh.write_text(STUB, encoding='utf-8')
    gh.chmod(gh.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    run_file = tmp / 'run.json'
    run_file.write_text(run_json, encoding='utf-8')
    env = dict(
        os.environ,
        PATH=f'{bindir}{os.pathsep}{os.environ["PATH"]}',
        GH_REPO='owner/repo',
        GITHUB_SERVER_URL='https://github.com',
        GH_STUB_LOG=str(tmp / 'stub.log'),
        GH_STUB_RUN_JSON=str(run_file),
        GH_STUB_FAILED_JOBS=failed_jobs,
        GH_STUB_JOB_LOG=job_log,
        GH_STUB_OPEN_ISSUE=open_issue,
    )
    proc = subprocess.run(
        ['bash', str(SCRIPT), *args, '424242'],
        capture_output=True,
        text=True,
        env=env,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    return (tmp / 'stub.log').read_text(encoding='utf-8')


def failed_run():
    return json.dumps(
        {
            'jobs': [
                {'databaseId': 7, 'name': 'rehearsal', 'conclusion': 'failure'},
                {'databaseId': 8, 'name': 'isolated', 'conclusion': 'success'},
                {'databaseId': 9, 'name': 'cut-dry-run', 'conclusion': 'cancelled'},
            ]
        }
    )


FAILED_JOBS = '7 rehearsal failure\n9 cut-dry-run cancelled'


def test_a_red_week_files_one_labelled_issue_naming_the_jobs(tmp_path):
    log = run_script(
        tmp_path,
        run_json=failed_run(),
        failed_jobs=FAILED_JOBS,
        job_log='Rehearsal run: https://github.com/owner/repo/actions/runs/777',
    )
    assert 'gh issue create --title Release rehearsal failed' in log
    assert '--label bug --label priority:high' in log
    assert 'rehearsal' in log and 'cut-dry-run' in log
    assert 'actions/runs/424242/job/7' in log
    assert 'actions/runs/777' in log


def test_a_red_week_comments_when_the_issue_is_already_open(tmp_path):
    log = run_script(tmp_path, run_json=failed_run(), failed_jobs=FAILED_JOBS, open_issue='12')
    assert 'gh issue comment 12' in log
    assert 'gh issue create' not in log


def test_a_green_week_closes_the_open_issue(tmp_path):
    log = run_script(tmp_path, '--close', run_json='{"jobs": []}', open_issue='12')
    assert 'gh issue close 12' in log
    assert 'actions/runs/424242' in log


def test_a_green_week_without_an_open_issue_stays_quiet(tmp_path):
    log = run_script(tmp_path, '--close', run_json='{"jobs": []}')
    assert 'gh issue create' not in log
    assert 'gh issue comment' not in log
    assert 'gh issue close' not in log

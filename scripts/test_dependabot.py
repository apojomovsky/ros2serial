# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Dependabot watches the registries, the freshness job watches the pins.

`.github/dependabot.yml` keeps the GitHub Actions and the Docker bases it
can parse on a monthly grouped schedule, while the scheduled freshness
workflow reports the `ci/versions.env` pins Dependabot cannot see as one
`needs-triage` issue. Bumps still land only through the usual pull request
gates: nothing auto-merges a Dependabot pull request.
"""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
DEPENDABOT = ROOT / '.github' / 'dependabot.yml'
FRESHNESS = ROOT / '.github' / 'workflows' / 'pin-freshness.yml'


def dependabot():
    assert DEPENDABOT.is_file(), '.github/dependabot.yml is missing'
    return yaml.safe_load(DEPENDABOT.read_text(encoding='utf-8'))


def updates_for(doc, ecosystem):
    return [
        entry for entry in doc.get('updates', []) if entry.get('package-ecosystem') == ecosystem
    ]


def test_the_actions_ecosystem_is_monthly_and_grouped():
    entries = updates_for(dependabot(), 'github-actions')
    assert entries, 'dependabot watches no github-actions ecosystem'
    for entry in entries:
        assert entry.get('directory') == '/', 'the actions entry watches the repository root'
        assert (entry.get('schedule') or {}).get('interval') == 'monthly'
        assert entry.get('groups'), 'the actions entry carries no update groups'


def dockerfile_directories():
    """Every directory holding a Dockerfile, with the root as '/'."""
    found = set()
    for path in sorted(ROOT.glob('**/Dockerfile')):
        parent = path.parent
        found.add('/' if parent == ROOT else '/' + parent.relative_to(ROOT).as_posix())
    return found


def test_every_dockerfile_directory_is_watched_monthly_and_grouped():
    doc = dependabot()
    entries = updates_for(doc, 'docker')
    watched = {entry.get('directory') for entry in entries}
    expected = dockerfile_directories()
    assert expected, 'no Dockerfiles found to cover'
    assert watched == expected, (
        'dependabot watches '
        + ', '.join(sorted(watched))
        + ' but the Dockerfiles live in '
        + ', '.join(sorted(expected))
    )
    for entry in entries:
        assert (entry.get('schedule') or {}).get('interval') == 'monthly'
        assert entry.get('groups'), 'a docker entry carries no update groups'


def test_every_entry_cools_down_new_releases():
    for entry in dependabot().get('updates', []):
        days = (entry.get('cooldown') or {}).get('default-days', 0)
        assert days >= 7, 'an updates entry cools down for less than a week'


def freshness_workflow():
    assert FRESHNESS.is_file(), '.github/workflows/pin-freshness.yml is missing'
    return yaml.safe_load(FRESHNESS.read_text(encoding='utf-8'))


def triggers(doc):
    return doc.get(True, doc.get('on'))


def test_the_freshness_job_runs_on_schedule_and_never_on_pull_requests():
    doc = freshness_workflow()
    on = triggers(doc)
    assert 'schedule' in on, 'the freshness workflow runs on no schedule'
    assert 'pull_request' not in on, 'the freshness workflow must not run on pull requests'
    assert 'workflow_dispatch' in on, 'the freshness workflow offers no manual run'


def test_the_freshness_job_files_issues_but_opens_no_pull_requests():
    doc = freshness_workflow()
    text = FRESHNESS.read_text(encoding='utf-8')
    assert 'tools/pin_freshness.py' in text, 'the freshness workflow runs no pin checker'
    assert 'needs-triage' in text, 'the freshness workflow names no needs-triage label'
    assert 'gh pr ' not in text, 'the freshness workflow must not open pull requests'
    granted = {}
    for job in (doc.get('jobs') or {}).values():
        for scope, level in (job.get('permissions') or {}).items():
            granted[scope] = level
    for scope, level in (doc.get('permissions') or {}).items():
        granted.setdefault(scope, level)
    assert granted.get('issues') == 'write', 'the freshness job cannot file its issue'
    assert granted.get('security-events') == 'read', (
        'the freshness job cannot read Dependabot alerts without security-events'
    )
    assert granted.get('pull-requests', 'read') != 'write', (
        'the freshness job must not write pull requests'
    )


def test_the_freshness_job_names_no_setting_note():
    text = FRESHNESS.read_text(encoding='utf-8')
    assert 'setting may be off' not in text
    assert 'setting as off' not in text


def test_no_workflow_auto_merges_a_dependabot_pull_request():
    """The only automatic merge is the release cut merging its own branch."""
    workflows = ROOT / '.github' / 'workflows'
    hits = []
    for path in sorted(workflows.glob('*.yml')):
        for number, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
            lowered = line.lower()
            collapsed = lowered.replace('-', '').replace('_', '')
            if (
                'merge --auto' in lowered
                or 'auto-merge' in lowered.replace('_', '-')
                or 'automerge' in collapsed
            ):
                if path.name != 'cut-release.yml':
                    hits.append(f'{path.name}:{number}: {line.strip()}')
            if 'dependabot' in lowered and ('merge' in lowered or 'approve' in lowered):
                hits.append(f'{path.name}:{number}: {line.strip()}')
    assert not hits, 'a workflow merges or approves Dependabot pull requests: ' + '; '.join(hits)

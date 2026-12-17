# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Every remote action stays pinned to a commit SHA.

A tag or a branch in `uses:` is mutable: the next push to that ref changes
what CI runs with no diff in this tree. Every remote step and every remote
reusable workflow call names a full commit SHA, with the version it came
from in a trailing comment so a bump stays reviewable. Local steps and
calls (`./...`) stay out: they already run this tree's own code.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / '.github' / 'workflows'
ACTIONS = ROOT / '.github' / 'actions'

LINE = re.compile(r'^\s*(?:-\s*)?uses:\s*(?P<ref>[^\s#]+)(?P<rest>.*)$')
SHA = re.compile(r'^[0-9a-f]{40}$')
VERSION = re.compile(r'^v\d[\w.+-]*$')

# Repositories the tree may call, so a new third-party action fails here
# until the maintainer lists it. GitHub-owned actions carry no owner guard:
# they stay available under the restricted Actions policy the PR enables.
THIRD_PARTY = {'docker/setup-buildx-action', 'docker/build-push-action'}


def problems_in_line(ref, rest):
    """Why one raw `uses:` value breaks the pin rule, or nothing."""
    if ref.startswith('./'):
        return []
    if ref.startswith('docker://'):
        return [f'{ref} names an image without a digest']
    name, sep, pin = ref.partition('@')
    if not sep or '/' not in name:
        return [f'{ref} is not an owner/repo@ref action']
    owner, repo = name.split('/')[0], '/'.join(name.split('/')[:2])
    if owner != 'actions' and repo not in THIRD_PARTY:
        return [f'{ref} calls an unlisted third-party action']
    if not SHA.match(pin or ''):
        return [f'{ref} pins no commit SHA']
    comment = rest.split('#', 1)
    if len(comment) < 2 or not VERSION.match(
        comment[1].strip().split()[0] if comment[1].strip() else ''
    ):
        return [f'{ref} carries no version comment']
    return []


def problems_in_file(path):
    """Pin problems in one workflow or composite action file."""
    found = []
    for number, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
        hit = LINE.match(line)
        if not hit:
            continue
        for problem in problems_in_line(hit.group('ref'), hit.group('rest')):
            found.append(f'{path.name}:{number}: {problem}')
    return found


def scanned_files():
    """Every workflow and composite action file the rule covers."""
    return (
        sorted(WORKFLOWS.glob('*.yml'))
        + sorted(WORKFLOWS.glob('*.yaml'))
        + sorted(ACTIONS.glob('*/action.yml'))
        + sorted(ACTIONS.glob('*/action.yaml'))
    )


def remote_uses():
    """Every remote `uses:` value in the scanned files."""
    refs = []
    for path in scanned_files():
        for line in path.read_text(encoding='utf-8').splitlines():
            hit = LINE.match(line)
            if hit and not hit.group('ref').startswith('./'):
                refs.append(hit.group('ref'))
    return refs


def test_the_scan_covers_the_known_workflows_and_actions():
    """The scan must see the files, or the rules below pass empty."""
    names = [path.name for path in scanned_files()]
    assert 'ci.yml' in names and 'action.yml' in [path.name for path in scanned_files()], names
    assert len(scanned_files()) >= 13, sorted(str(path) for path in scanned_files())


def test_every_remote_use_names_a_listed_action_at_a_full_sha():
    """Tags, branches and unlisted actions fail the pin rule."""
    bad = [problem for path in scanned_files() for problem in problems_in_file(path)]
    assert not bad, 'unpinned action: ' + '; '.join(bad)


def test_a_tagged_action_fails():
    """A version tag is not a pin, even with a comment."""
    assert problems_in_line('actions/checkout@v4.2.2', ' # v4.2.2')


def test_a_floating_major_fails():
    """A major-only tag moves, so it fails with or without a comment."""
    assert problems_in_line('actions/upload-artifact@v4', '')
    assert problems_in_line('actions/upload-artifact@v4', ' # v4')


def test_a_short_sha_fails():
    """An abbreviated SHA still resolves through the mutable ref."""
    assert problems_in_line('actions/checkout@11bd719', ' # v4.2.2')


def test_a_pin_without_a_version_comment_fails():
    """A bare SHA gives a reviewer nothing to bump against."""
    sha = '11bd71901bbe5b1630ceea73d27597364c9af683'
    assert problems_in_line(f'actions/checkout@{sha}', '')


def test_an_unlisted_third_party_action_fails():
    """A new third-party action waits for the maintainer to list it."""
    sha = '11bd71901bbe5b1630ceea73d27597364c9af683'
    assert problems_in_line(f'someone/else@{sha}', ' # v1.2.3')


def test_a_listed_docker_action_at_a_sha_with_a_comment_passes():
    """The buildx and build-push actions stay allowed once pinned."""
    sha = 'f87e5991a6d7451dcb8d9637bfbc97413f497069'
    assert problems_in_line(f'docker/setup-buildx-action@{sha}', ' # v4.4.1') == []


def test_a_pinned_github_action_with_a_comment_passes():
    """The common case: GitHub-owned, full SHA, version comment."""
    sha = '11bd71901bbe5b1630ceea73d27597364c9af683'
    assert problems_in_line(f'actions/checkout@{sha}', ' # v4.2.2') == []


def test_a_local_step_or_call_passes():
    """Local steps and reusable calls already run this tree's code."""
    assert problems_in_line('./.github/actions/dev-image', '') == []
    assert problems_in_line('./.github/workflows/nightly-jobs.yml', '') == []

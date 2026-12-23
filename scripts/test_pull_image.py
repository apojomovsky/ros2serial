# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""CI pulls no image through the runner's own Docker Hub login (#1099).

Hosted runners ship with a Docker Hub login no workflow here controls, and
when Docker Hub rejects it every pull fails, public images included. The
pinned images come from credential-free mirrors, and the pulls a step makes
itself retry with backoff through scripts/pull-image.sh.
"""

import os
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'pull-image.sh'
ACTION = ROOT / '.github' / 'actions' / 'dev-image' / 'action.yml'
OFFICIAL = 'public.ecr.aws/docker/library/'

MIRROR = 'mirror.invalid/tool:1@sha256:' + '1' * 64
HUB = 'hub.invalid/tool:1@sha256:' + '1' * 64

# Fails the first STUB_FAILURES pulls; records every docker call.
DOCKER_STUB = """#!/usr/bin/env bash
echo "$*" >> "$STUB_RECORD"
if [ "$1" = image ]; then [ "$3" = "${STUB_LOCAL:-}" ]; exit; fi
echo "noise on stdout"
[ "$(grep -c '^pull' "$STUB_RECORD")" -gt "$STUB_FAILURES" ]
"""


def pull(tmp_path, *refs, failures=0, local='', tries='2'):
    stub = tmp_path / 'bin' / 'docker'
    stub.parent.mkdir()
    stub.write_text(DOCKER_STUB)
    stub.chmod(0o755)
    record = tmp_path / 'calls.txt'
    record.write_text('')
    env = dict(os.environ)
    env.update(
        PATH=f'{stub.parent}:{env["PATH"]}',
        STUB_RECORD=str(record),
        STUB_FAILURES=str(failures),
        STUB_LOCAL=local,
        R2S_PULL_TRIES=tries,
        R2S_PULL_DELAY='0',
    )
    proc = subprocess.run(
        ['bash', str(SCRIPT), *refs], capture_output=True, text=True, env=env, timeout=60
    )
    pulls = [line for line in record.read_text().splitlines() if line.startswith('pull')]
    return proc, pulls


def test_the_first_reference_that_pulls_is_printed_alone(tmp_path):
    proc, pulls = pull(tmp_path, MIRROR, HUB)
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout == MIRROR + '\n'
    assert pulls == [f'pull {MIRROR}']


def test_a_refused_mirror_falls_back_to_the_next_reference(tmp_path):
    proc, _ = pull(tmp_path, MIRROR, HUB, failures=1)
    assert proc.stdout == HUB + '\n', proc.stderr


def test_the_whole_list_is_retried(tmp_path):
    proc, pulls = pull(tmp_path, MIRROR, HUB, failures=2)
    assert proc.stdout == MIRROR + '\n', proc.stderr
    assert len(pulls) == 3


def test_an_exhausted_pull_fails_and_prints_no_reference(tmp_path):
    proc, pulls = pull(tmp_path, MIRROR, HUB, failures=99)
    assert proc.returncode == 1
    assert proc.stdout == ''
    assert len(pulls) == 4


def test_a_local_image_is_not_pulled_again(tmp_path):
    proc, pulls = pull(tmp_path, MIRROR, HUB, local=HUB)
    assert proc.stdout == HUB + '\n', proc.stderr
    assert pulls == []


@pytest.mark.parametrize('refs', [(), ('tool:1',)])
def test_a_reference_without_a_digest_is_a_usage_error(tmp_path, refs):
    proc, pulls = pull(tmp_path, *refs)
    assert proc.returncode == 2
    assert pulls == []


def image_pins():
    lines = (ROOT / 'ci' / 'versions.env').read_text(encoding='utf-8').splitlines()
    pairs = (line.split('=', 1) for line in lines if line and not line.startswith('#'))
    return {name: value for name, value in pairs if name.endswith('_IMAGE')}


def test_every_official_image_comes_from_the_credential_free_mirror():
    pins = image_pins()
    # The one image outside the official library; pull-image.sh fetches it.
    assert pins.pop('BUILDKIT_IMAGE').startswith('moby/buildkit:')
    assert pins
    for name, image in pins.items():
        assert image.startswith(OFFICIAL), f'{name} pulls through Docker Hub: {image}'


def buildx_step_lists():
    lists = {'dev-image': yaml.safe_load(ACTION.read_text(encoding='utf-8'))['runs']['steps']}
    for path in sorted((ROOT / '.github' / 'workflows').glob('*.yml')):
        jobs = yaml.safe_load(path.read_text(encoding='utf-8'))['jobs']
        for name, job in jobs.items():
            steps = job.get('steps', [])
            if any('setup-buildx-action' in str(step.get('uses')) for step in steps):
                lists[f'{path.name}:{name}'] = steps
    return lists


def test_every_builder_boots_from_the_pulled_buildkit_image():
    """Left to its default, setup-buildx pulls BuildKit from Docker Hub, once."""
    lists = buildx_step_lists()
    assert len(lists) >= 2, sorted(lists)
    for where, steps in lists.items():
        at = next(i for i, s in enumerate(steps) if 'setup-buildx-action' in str(s.get('uses')))
        options = steps[at].get('with', {}).get('driver-opts', '')
        assert options == 'image=${{ steps.buildkit.outputs.image }}', where
        before = [step for step in steps[:at] if step.get('id') == 'buildkit']
        assert before and 'scripts/pull-image.sh' in before[0]['run'], where


def test_no_workflow_logs_in_to_docker_hub():
    for path in (ROOT / '.github').rglob('*.yml'):
        assert 'docker/login-action' not in path.read_text(encoding='utf-8'), path

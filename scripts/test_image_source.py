# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""CI falls back to a public mirror when Docker Hub refuses the runner (#1099).

Hosted runners ship with a Docker Hub login no workflow here controls, and
while Docker Hub rejects it every pull fails, public images included. Each
image a job needs goes through scripts/image-source.sh before the pull.
"""

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'image-source.sh'
WORKFLOWS = ROOT / '.github' / 'workflows'
ACTION = ROOT / '.github' / 'actions' / 'dev-image' / 'action.yml'

DIGEST = '@sha256:' + '1' * 64
ROS = 'ros:jazzy-ros-base-noble' + DIGEST
GOOGLE = 'mirror.gcr.io/library/'
AMAZON = 'public.ecr.aws/docker/library/'

# Refuses a probe whose reference starts with a word of STUB_REFUSED.
DOCKER_STUB = """#!/usr/bin/env bash
echo "$*" >> "$STUB_RECORD"
if [ "$1" = image ]; then [ "$3" = "${STUB_LOCAL:-}" ]; exit; fi
for prefix in $STUB_REFUSED; do
  case "$3" in "$prefix"*) echo "unauthorized: refused" >&2; exit 1 ;; esac
done
echo '{}'
"""


def run(tmp_path, *argv, refused='', local=''):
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
        STUB_REFUSED=refused,
        STUB_LOCAL=local,
        R2S_PROBE_TRIES='2',
        R2S_PROBE_DELAY='0',
    )
    proc = subprocess.run(
        ['bash', *map(str, argv)], capture_output=True, text=True, env=env, timeout=60
    )
    calls = record.read_text().splitlines()
    return proc, [call for call in calls if call.startswith('manifest')]


def test_docker_hub_stays_the_source_while_it_answers(tmp_path):
    proc, probes = run(tmp_path, SCRIPT, ROS)
    assert proc.stdout == ROS + '\n', proc.stderr
    assert probes == ['manifest inspect ros' + DIGEST], 'one probe, by digest alone'


def test_a_digest_without_a_tag_is_probed_as_given(tmp_path):
    _, probes = run(tmp_path, SCRIPT, 'ros' + DIGEST)
    assert probes == ['manifest inspect ros' + DIGEST]


def test_a_refused_docker_hub_falls_back_to_the_first_mirror(tmp_path):
    proc, _ = run(tmp_path, SCRIPT, ROS, refused='ros')
    assert proc.stdout == GOOGLE + ROS + '\n', proc.stderr
    assert 'unauthorized: refused' in proc.stderr, 'the log keeps the refusal'


def test_a_throttled_mirror_falls_back_to_the_next(tmp_path):
    proc, _ = run(tmp_path, SCRIPT, ROS, refused='ros mirror.gcr.io')
    assert proc.stdout == AMAZON + ROS + '\n', proc.stderr


def test_an_image_nobody_serves_is_retried_then_left_to_the_pull(tmp_path):
    proc, probes = run(tmp_path, SCRIPT, ROS, refused='ros mirror.gcr.io public.ecr.aws')
    assert proc.returncode == 0
    assert proc.stdout == ROS + '\n'
    assert len(probes) == 6


def test_an_unofficial_image_has_no_library_mirror(tmp_path):
    proc, probes = run(tmp_path, SCRIPT, 'moby/buildkit:tag', refused='moby')
    assert proc.stdout == 'mirror.gcr.io/moby/buildkit:tag\n', proc.stderr
    assert probes[0] == 'manifest inspect moby/buildkit:tag'


def test_a_local_image_needs_no_registry(tmp_path):
    proc, probes = run(tmp_path, SCRIPT, ROS, local=ROS)
    assert proc.stdout == ROS + '\n'
    assert probes == []


@pytest.mark.parametrize('argv', [(), ('',), ('a', 'b')])
def test_anything_but_one_image_is_a_usage_error(tmp_path, argv):
    proc, _ = run(tmp_path, SCRIPT, *argv)
    assert proc.returncode == 2


def test_the_job_containers_take_the_reachable_source(tmp_path):
    root = tmp_path / 'tree'
    (root / 'scripts').mkdir(parents=True)
    for name in ('bridge-images.sh', 'image-source.sh'):
        shutil.copy2(ROOT / 'scripts' / name, root / 'scripts' / name)
    (root / 'ci').mkdir()
    (root / 'ci' / 'versions.env').write_text(f'ROS_JAZZY_IMAGE={ROS}\n')
    proc, _ = run(tmp_path, root / 'scripts' / 'bridge-images.sh', '--reachable', refused='ros')
    assert proc.returncode == 0, proc.stderr
    out = dict(line.split('=', 1) for line in proc.stdout.splitlines())
    assert json.loads(out['images']) == {'jazzy': GOOGLE + ROS}


def steps_by_job():
    """Every step list that can pull an image, the composite action included."""
    found = {'dev-image': yaml.safe_load(ACTION.read_text(encoding='utf-8'))['runs']['steps']}
    for path in sorted(WORKFLOWS.glob('*.yml')):
        jobs = yaml.safe_load(path.read_text(encoding='utf-8'))['jobs']
        found.update({f'{path.name}:{name}': job.get('steps', []) for name, job in jobs.items()})
    return found


def test_every_job_that_names_containers_asks_for_the_reachable_source():
    runs = [
        line.strip()
        for steps in steps_by_job().values()
        for step in steps
        for line in str(step.get('run', '')).splitlines()
        if 'scripts/bridge-images.sh' in line
    ]
    assert len(runs) >= 4, runs
    assert all('bridge-images.sh --reachable' in line for line in runs), runs


def test_every_builder_boots_and_builds_from_the_reachable_source():
    builders = {
        where: steps
        for where, steps in steps_by_job().items()
        if any('setup-buildx-action' in str(step.get('uses')) for step in steps)
    }
    assert len(builders) >= 2, sorted(builders)
    for where, steps in builders.items():
        at = next(i for i, s in enumerate(steps) if 'setup-buildx-action' in str(s.get('uses')))
        options = steps[at].get('with', {}).get('driver-opts')
        assert options == 'image=${{ steps.source.outputs.buildkit }}', where
        source = next((step for step in steps[:at] if step.get('id') == 'source'), None)
        assert source and source['run'].count('scripts/image-source.sh') == 2, where
        assert 'steps.source.outputs.base' in json.dumps(steps[at + 1 :]), where


def test_the_mermaid_check_asks_for_the_reachable_source():
    text = (ROOT / 'scripts' / 'lint-docs.sh').read_text(encoding='utf-8')
    assert 'scripts/image-source.sh' in text

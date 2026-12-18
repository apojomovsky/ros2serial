# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Every base image is digest-pinned and every download is hash-verified.

`tools/docker_pins.py` reads the Dockerfiles against ci/versions.env and
fails on a tag-only FROM, a pin default beside versions.env, a curl without
-f or without a sha256 check, and a pip install without --require-hashes
from a lock file. These tests drive the gate on fixture trees for each rule
and on the repository itself for the live pins.
"""

from pathlib import Path

import docker_pins

ROOT = Path(__file__).resolve().parent.parent

DIGEST = '0' * 64
PINS = (
    'ROS_IMAGE=ros:jazzy-ros-base-noble@sha256:' + DIGEST + '\n'
    'UBUNTU_IMAGE=ubuntu:24.04@sha256:' + DIGEST + '\n'
    'TASK_SHA256=' + DIGEST + '\n'
)

DOCKERFILE = """\
ARG ROS_IMAGE
FROM ${ROS_IMAGE} AS base
FROM base AS dev
"""

PIP = """\
COPY ci/requirements-dev.lock /tmp/requirements.lock
RUN /opt/venv/bin/pip install --no-cache-dir --require-hashes -r /tmp/requirements.lock
"""

LOCK = 'ruff==0.17.1 \\\n    --hash=sha256:' + DIGEST + '\n'


def tree(tmp_path: Path, versions: str = PINS, files: dict[str, str] | None = None) -> Path:
    (tmp_path / 'scripts').mkdir()
    (tmp_path / 'ci').mkdir()
    (tmp_path / 'ci' / 'versions.env').write_text(versions)
    (tmp_path / 'docker' / 'mutation').mkdir(parents=True)
    (tmp_path / 'docker' / 'bigendian').mkdir(parents=True)
    (tmp_path / 'docker' / 'esp32-qemu').mkdir(parents=True)
    (tmp_path / 'Dockerfile').write_text(DOCKERFILE)
    ubuntu = 'FROM ${UBUNTU_IMAGE}\n'
    (tmp_path / 'docker' / 'mutation' / 'Dockerfile').write_text(ubuntu)
    (tmp_path / 'docker' / 'bigendian' / 'Dockerfile').write_text(ubuntu)
    esp32 = tmp_path / 'docker' / 'esp32-qemu' / 'Dockerfile'
    esp32.write_text('ARG DEV_IMAGE\nFROM ${DEV_IMAGE}\n')
    (tmp_path / '.github' / 'workflows').mkdir(parents=True)
    (tmp_path / '.github' / 'workflows' / 'nightly-jobs.yml').write_text('jobs: {}\n')
    (tmp_path / 'scripts' / 'run-bigendian.sh').write_text('#!/usr/bin/env bash\n')
    for path, text in (files or {}).items():
        target = tmp_path / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text)
    return tmp_path


def errors(root: Path) -> list[str]:
    return docker_pins.check_tree(root)


def test_a_clean_tree_passes(tmp_path):
    assert errors(tree(tmp_path)) == []


def test_a_tag_only_ros_base_is_refused(tmp_path):
    root = tree(tmp_path, versions=PINS.replace('@sha256:' + DIGEST, '', 1))
    assert any('ROS_IMAGE' in err for err in errors(root))


def test_a_missing_ubuntu_base_is_refused(tmp_path):
    root = tree(tmp_path, versions='ROS_IMAGE=ros:jazzy-ros-base-noble@sha256:' + DIGEST + '\n')
    assert any('UBUNTU_IMAGE' in err for err in errors(root))


def test_a_tag_only_from_line_is_refused(tmp_path):
    root = tree(tmp_path, files={'docker/mutation/Dockerfile': 'FROM ubuntu:24.04\n'})
    assert any('tag-only FROM' in err for err in errors(root))


def test_a_from_naming_an_unpinned_variable_is_refused(tmp_path):
    root = tree(tmp_path, files={'Dockerfile': 'ARG ROS_IMAGE\nFROM ${ROS_IMAGE} AS base\n'})
    (root / 'ci' / 'versions.env').write_text('UBUNTU_IMAGE=ubuntu:24.04@sha256:' + DIGEST + '\n')
    assert any('ROS_IMAGE' in err for err in errors(root))


def test_a_pin_default_beside_versions_env_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'docker/mutation/Dockerfile': ('ARG UBUNTU_IMAGE=ubuntu:24.04\nFROM ${UBUNTU_IMAGE}\n')
        },
    )
    assert any('outside ci/versions.env' in err for err in errors(root))


def test_a_curl_without_fail_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE
            + ('RUN curl -sSL -o /tmp/x.tar.gz https://example.com/x.tar.gz\n')
        },
    )
    assert any('without -f' in err for err in errors(root))


def test_a_piped_curl_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE
            + ('RUN curl -fsSL https://example.com/x.tar.gz | tar -xz -C /usr/local/bin\n')
        },
    )
    assert any('piped' in err for err in errors(root))


def test_a_fetch_without_a_hash_check_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE
            + (
                'RUN curl -fsSL -o /tmp/x.tar.gz https://example.com/x.tar.gz \\\n'
                '    && tar -xz -C /opt -f /tmp/x.tar.gz\n'
            )
        },
    )
    assert any('without a sha256 check' in err for err in errors(root))


def test_a_pip_install_without_hashes_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE
            + ('RUN /opt/venv/bin/pip install --no-cache-dir "ruff==0.17.1"\n')
        },
    )
    assert any('--require-hashes' in err for err in errors(root))


def test_a_pip_requirement_file_outside_the_build_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE
            + ('RUN /opt/venv/bin/pip install --require-hashes -r /tmp/requirements.lock\n')
        },
    )
    assert any('no file the Dockerfile copies in' in err for err in errors(root))


def test_a_lock_record_without_a_hash_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE + PIP,
            'ci/requirements-dev.lock': 'ruff==0.17.1\n',
        },
    )
    assert any('carries no --hash' in err for err in errors(root))


def test_a_lock_drifting_from_versions_env_is_refused(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE + PIP,
            'ci/requirements-dev.lock': 'ruff==0.17.0 \\\n    --hash=sha256:' + DIGEST + '\n',
            'ci/versions.env': PINS + 'RUFF_VERSION=0.17.1\n',
        },
    )
    assert any('drifts' in err for err in errors(root))


def test_a_lock_tracking_versions_env_passes(tmp_path):
    root = tree(
        tmp_path,
        files={
            'Dockerfile': DOCKERFILE + PIP,
            'ci/requirements-dev.lock': LOCK,
            'ci/versions.env': PINS + 'RUFF_VERSION=0.17.1\n',
        },
    )
    assert errors(root) == []


def test_the_repository_itself_passes_the_gate():
    assert docker_pins.check_tree(ROOT) == []


def test_the_live_base_pins_are_digests():
    pins = docker_pins.read_pins(ROOT)
    assert docker_pins.DIGEST.match(pins['ROS_IMAGE']), pins['ROS_IMAGE']
    assert docker_pins.DIGEST.match(pins['UBUNTU_IMAGE']), pins['UBUNTU_IMAGE']
    assert pins['ROS_IMAGE'].split('@')[0] == pins['ROS_JAZZY_IMAGE'].split('@')[0]


def test_the_nightly_pins_live_in_versions_env_only():
    pins = docker_pins.read_pins(ROOT)
    for name in (
        'MULL_VERSION',
        'MULL_SHA256',
        'MULL_LLVM_SHA256',
        'QEMU_VERSION',
        'GCC_S390X_VERSION',
        'MUTMUT_VERSION',
        'UBUNTU_IMAGE',
        'CLANG_VERSION',
        'LLVM_VERSION',
    ):
        assert name in pins, f'ci/versions.env names no {name}'
    for path in ('docker/mutation/Dockerfile', 'docker/bigendian/Dockerfile'):
        text = (ROOT / path).read_text()
        assert docker_pins.check_arg_defaults(path, text) == []


def test_the_dev_image_verifies_its_downloads():
    text = (ROOT / 'Dockerfile').read_text()
    assert 'ARDUINO_CLI_SHA256' in text
    assert 'curl -fsSL -o /tmp/arduino-cli.tar.gz' in text
    assert 'sha256sum -c' in text
    assert '| tar' not in text


def test_the_mutation_image_verifies_its_downloads():
    text = (ROOT / 'docker' / 'mutation' / 'Dockerfile').read_text()
    assert 'curl -fsSL -o /tmp/mull.deb' in text
    assert 'MULL_SHA256' in text and 'MULL_LLVM_SHA256' in text
    assert text.count('sha256sum -c') == 2
    assert 'curl -sSL' not in text.replace('curl -fsSL', '')


def test_the_python_installs_require_hashes_from_lock_files():
    for path, lock in (
        ('Dockerfile', 'ci/requirements-dev.lock'),
        ('docker/mutation/Dockerfile', 'ci/requirements-mutation.lock'),
        ('docker/bigendian/Dockerfile', 'ci/requirements-bigendian.lock'),
    ):
        text = (ROOT / path).read_text()
        assert '--require-hashes' in text, path
        assert lock in text, path
        assert (ROOT / lock).is_file(), lock

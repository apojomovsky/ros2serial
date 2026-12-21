# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The generator package installs with pip and builds with colcon."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
from r2s_gen.version import PROTOCOL_VERSION
from r2s_gen.version import __version__
from support import checkout_tree
from support import require_checkout

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT / 'gen'
# None in an isolated build: the copy then carries the generator alone.
CPP_TREE = checkout_tree('cpp')


def run(command, **kwargs):
    return subprocess.run(command, capture_output=True, text=True, **kwargs)


def copied_package(tmp_path: Path) -> Path:
    """Copy the package, so a build leaves its artifacts out of the repository."""
    package = tmp_path / 'gen'
    shutil.copytree(
        PACKAGE,
        package,
        ignore=shutil.ignore_patterns('__pycache__', '*.egg-info', 'build', 'firmware_stage'),
    )
    # The wheel ships the C++ layer's tree as package data, so the copy
    # carries it beside the package, where setup.py looks for it.
    if CPP_TREE is not None:
        shutil.copytree(CPP_TREE, tmp_path / 'cpp', ignore=shutil.ignore_patterns('__pycache__'))
    # An isolated build stages only the generator: sibling trees stay behind,
    # which is exactly the shape this test then pip-installs.
    for directory in ('core', 'ports/arduino', 'examples'):
        tree = checkout_tree(directory)
        if tree is not None:
            shutil.copytree(tree, tmp_path / directory)
    return package


def clean_env(**overrides: str) -> dict:
    env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
    env.update(overrides)
    return env


def install_package(tmp_path: Path):
    """Pip-install the generator into a fresh venv, returning its bin directory."""
    venv = tmp_path / 'venv'
    created = run([sys.executable, '-m', 'venv', '--system-site-packages', str(venv)])
    assert created.returncode == 0, created.stderr
    installed = run(
        [
            str(venv / 'bin' / 'pip'),
            'install',
            '--no-index',
            '--no-build-isolation',
            # The venv hides the image's pip packages, so an offline install
            # takes no dependencies: the image already provides them, and the
            # fresh-venv test covers resolving them from the network.
            '--no-deps',
            '--disable-pip-version-check',
            str(copied_package(tmp_path)),
        ],
        env=clean_env(),
    )
    assert installed.returncode == 0, installed.stdout + installed.stderr
    return venv / 'bin'


def _versions_pins() -> dict:
    """The ci/versions.env pins, later assignments winning as in a shell."""
    versions = require_checkout('ci', 'versions.env')
    pins = {}
    for line in Path(versions).read_text(encoding='utf-8').splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith('#') or '=' not in stripped:
            continue
        key, _, value = stripped.partition('=')
        pins[key.strip()] = value.strip()
    return pins


def test_the_wheel_metadata_requires_the_pinned_runtime_deps(tmp_path):
    # A pip install must pull the config dependencies itself: the wheel
    # metadata carries their floors, which track ci/versions.env.
    pins = _versions_pins()
    bindir = install_package(tmp_path)
    printed = run(
        [
            str(bindir / 'python'),
            '-c',
            'import importlib.metadata as m; '
            'print("\\n".join(sorted(m.distribution("r2s_gen").requires or [])))',
        ],
        env=clean_env(),
    )
    assert printed.returncode == 0, printed.stderr
    requires = [
        line.strip().lower().replace(' ', '')
        for line in printed.stdout.splitlines()
        if line.strip()
    ]
    assert f'pyyaml>={pins["PYYAML_VERSION"].lower()}' in requires, printed.stdout
    assert f'jsonschema>={pins["JSONSCHEMA_VERSION"].lower()}' in requires, printed.stdout


def test_a_fresh_venv_pip_install_runs_r2s_gen_check(tmp_path):
    # The documented route installs from the network, so this venv hides the
    # system site packages: the declared dependencies must satisfy the check.
    venv = tmp_path / 'fresh'
    created = run([sys.executable, '-m', 'venv', str(venv)])
    assert created.returncode == 0, created.stderr
    installed = run(
        [
            str(venv / 'bin' / 'pip'),
            'install',
            '--disable-pip-version-check',
            str(copied_package(tmp_path)),
        ],
        env=clean_env(),
    )
    assert installed.returncode == 0, installed.stdout + installed.stderr
    config = tmp_path / 'r2s.yaml'
    config.write_text(
        'node: base_controller\n'
        'topics:\n'
        '  - name: battery\n'
        '    type: std_msgs/msg/Float32\n'
        '    direction: pub\n',
        encoding='utf-8',
    )
    checked = run(
        [str(venv / 'bin' / 'r2s-gen'), 'check', '--config', str(config)],
        env=clean_env(),
    )
    assert checked.returncode == 0, checked.stdout + checked.stderr


def test_pip_installs_the_generator_into_a_fresh_venv(tmp_path):
    # System site packages carry the pinned setuptools, so the build runs offline.
    bindir = install_package(tmp_path)
    printed = run([str(bindir / 'r2s-gen'), 'version'], env=clean_env())
    assert printed.returncode == 0, printed.stderr
    assert f'r2s-gen {__version__}' in printed.stdout
    assert f'protocol version {PROTOCOL_VERSION}' in printed.stdout
    site_packages = next((tmp_path / 'venv' / 'lib').glob('python*/site-packages'))
    assert (
        site_packages / 'r2s_gen' / 'snapshots' / 'jazzy' / 'sensor_msgs' / 'msg' / 'Imu.msg'
    ).is_file()
    assert (
        site_packages / 'r2s_gen' / 'snapshots' / 'jazzy' / 'std_srvs' / 'srv' / 'Trigger.srv'
    ).is_file()
    assert (site_packages / 'r2s_gen' / 'schema' / 'r2s.schema.json').is_file()


def test_the_wheel_ships_no_firmware_trees(tmp_path):
    # The firmware trees travel through the installed ROS shares, not the
    # wheel: a pip install carries the generator but no firmware (#736).
    install_package(tmp_path)
    site_packages = next((tmp_path / 'venv' / 'lib').glob('python*/site-packages'))
    assert not (site_packages / 'r2s_gen' / 'cpp').exists()
    assert not (site_packages / 'r2s_gen' / 'firmware').exists()


def test_pip_install_cannot_stage_a_library_without_the_ros_shares(tmp_path):
    # Without a checkout or an installed ROS workspace the firmware trees are
    # nowhere to be found, so the library command fails naming the package
    # instead of shipping an incomplete library.
    bindir = install_package(tmp_path)
    staged = run(
        [str(bindir / 'r2s-arduino'), 'library', '--out', str(tmp_path / 'library')],
        cwd=tmp_path,
        env=clean_env(),
    )
    assert staged.returncode != 0
    assert 'r2s_core' in staged.stderr
    assert not (tmp_path / 'library').exists()


@pytest.mark.skipif(shutil.which('colcon') is None, reason='colcon is not installed')
def test_colcon_builds_the_ament_python_package(tmp_path):
    package = copied_package(tmp_path)
    workspace = tmp_path / 'ws'
    workspace.mkdir()
    built = run(
        [
            'colcon',
            '--log-base',
            str(workspace / 'log'),
            'build',
            '--base-paths',
            str(package),
            '--build-base',
            str(workspace / 'build'),
            '--install-base',
            str(workspace / 'install'),
        ],
        cwd=workspace,
        env=clean_env(),
    )
    assert built.returncode == 0, built.stdout + built.stderr
    installed = workspace / 'install' / 'r2s_gen'
    assert (installed / 'lib' / 'r2s_gen' / 'r2s-gen').is_file()
    assert (
        installed / 'share' / 'ament_index' / 'resource_index' / 'packages' / 'r2s_gen'
    ).is_file()
    assert (installed / 'share' / 'r2s_gen' / 'package.xml').is_file()
    # The entry script needs the workspace's site-packages, as the ament pythonpath hook sets it.
    site_packages = next((installed / 'lib').glob('python*/site-packages'))
    assert (
        site_packages / 'r2s_gen' / 'snapshots' / 'jazzy' / 'std_msgs' / 'msg' / 'Header.msg'
    ).is_file()
    assert (site_packages / 'r2s_gen' / 'schema' / 'r2s.schema.json').is_file()
    printed = run(
        [str(installed / 'lib' / 'r2s_gen' / 'r2s-gen'), 'version'],
        env=clean_env(PYTHONPATH=str(site_packages)),
    )
    assert printed.returncode == 0, printed.stderr
    assert f'r2s-gen {__version__}' in printed.stdout
    assert f'protocol version {PROTOCOL_VERSION}' in printed.stdout
